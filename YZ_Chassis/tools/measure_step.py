#!/usr/bin/env python3
"""Check a rigid-body step envelope against YZ CAD and LingBug animation samples.

python3 -B measure_step.py YZ.SLDASM [LingBug-chassis.SLDASM] [--radius 76.25]
Requires measure_cad.py and sldkit. This script reports offline geometry only.
Angles are in degrees from forward towards up. Lengths are in mm.
"""
import argparse
from cmath import rect, phase
from math import asin, acos, cos, degrees, radians, sin, sqrt, isfinite
from pathlib import Path
import json
import re
import struct

from measure_cad import pivots, read_frames, sldkit, need


def zero(fn, low, high):
    first, last = fn(low), fn(high)
    need(first * last <= 0, 'missing bracket')
    for _ in range(64):
        mid = (low + high) * 0.5
        if first * fn(mid) <= 0:
            high = mid
        else:
            low = mid
    return 0.5 * (low + high)


def stream(path, key):
    inv = sldkit.inspect_file(path).inventory
    block, = [e for e in inv.entries if e.path == key and e.decoded_size]
    need(block.decoded_size < 100_000_000, 'unexpected stream size')
    return sldkit.extract_file(path, block.id).data


def guide_centres(path):
    # P088 is a chassis-body item, outside measure_cad's four wheel assemblies.
    data = stream(path, 'Contents/DisplayLists')
    centers = []
    for m in re.finditer(b'\xff\xfe\xff', data):
        p = m.end()
        if p+4 > len(data):
            continue
        n = data[p]
        p += 1
        if n == 255:
            n, = struct.unpack_from('<H', data, p)
            p += 2
        if not 15 <= n < 400:
            continue
        q = p + n*2
        label = data[p:q].decode('utf-16le', errors='replace')
        if not label.startswith('YZ-底盘-A009-') or '/YZ-底盘-P088-' not in label:
            continue
        if data[q:q+1] not in (b'\x00', b'\x01'):
            continue
        x,y,z,scale = struct.unpack_from('<4d', data, q + 1 + 72 * data[q])
        need(abs(scale-1) < 1e-7 and 0.09 < abs(z) < 0.11, 'invalid guide')
        centers.append(complex(-1000*x,1000*y))
    need(len(centers)==2 and abs(centers[0]-centers[1]) < .001, 'guide mismatch')
    return centers[0]


class Geometry:
    def __init__(self, path):
        frames = list(read_frames(path))
        axes = pivots(frames)
        self.origin = axes['A']
        b,c,d,e,f = (axes[q]-self.origin for q in 'BCDEF')
        self.d, self.f = d,f
        self.ab, self.bc, self.cd = abs(b),abs(c-b),abs(d-c)
        self.ratio=(e-c)/(c-b)
        need(((c-b)/(d-b)).imag > 0, 'wrong closure branch')
        parts = {}
        for label,xy,z,_ in frames:
            name = label.split('/')[-1].split('@')[0]
            if name.startswith('YZ-底盘-'):
                parts.setdefault(name[6:10],[]).append(xy-self.origin)
        self.spring_coupler=(parts['P066'][0]-c)/(e-c)
        self.spring_rocker=(parts['P067'][0]-c)/(d-c)
        small,large = parts['P023'], parts['P027']
        for x in (small,large):
            need(len(x)==2 and abs(x[0]-x[1]) < .001, 'pulley mismatch')
        need(abs(large[0]-f) < .001, 'large pulley not concentric')
        self.tip = small[0]-large[0]
        self.guide = guide_centres(path)-self.origin-f
        result=self.pose(degrees(phase(b)))
        need(max(abs(v-u) for u,v in zip((b,c,e), result[:3]))<1e-5, 'saved pose mismatch')

    def pose(self, theta):
        b = rect(self.ab,radians(theta))
        dist = abs(self.d - b)
        need(abs(self.bc-self.cd)<dist<self.bc+self.cd, 'singularity or no closure')
        along = (self.bc**2-self.cd**2+dist**2)/(2*dist)
        h = sqrt(self.bc**2-along**2)
        c = b + (self.d-b)/dist * complex(along,h)
        e = c + self.ratio*(c-b)
        g = c + (self.d-c)*self.spring_rocker
        p = c + (e-c)*self.spring_coupler
        return b,c,e,g,p

    def delta(self, theta):
        return self.f - self.pose(theta)[2]

    def depth(self, theta):
        return self.delta(theta).imag

    def derivative(self, theta):
        return (self.delta(theta+1e-4)-self.delta(theta-1e-4))/2e-4

    def sample(self, theta):
        _, _, e, g, p = self.pose(theta)
        delta = self.f-e
        return dict(theta_deg=theta, depth_mm=delta.imag, axle_mm=delta.real,
                    gas_eye_spacing_mm=abs(g-p), depth_mm_per_deg=self.derivative(theta).imag)

    def envelope(self):
        hi=degrees(phase(self.d)+acos((abs(self.d)**2+self.ab**2-(self.bc+self.cd)**2)/
                                      (2*abs(self.d)*self.ab)))-360
        collinear=zero(lambda t:(self.pose(t)[1]/self.pose(t)[0]).imag,-125,-120)
        peak=zero(lambda t:self.derivative(t).imag,-140,-130)
        flat=zero(self.depth,-42,-35)
        maxwheel=zero(lambda t:self.derivative(t).real,-85,-75)
        theta200=zero(lambda t:self.depth(t)-200,-110,-100)
        second=zero(lambda t:self.depth(t)-200,-160,-150)
        need(all(self.derivative(flat+(theta200-flat)*i/2000).imag<0
                 for i in range(2001)), 'non-monotonic path')
        return dict(collinear_BCD_deg=hi, collinear_ABC=self.sample(collinear),
                    maximum_vertical=self.sample(peak), maximum_axle=self.sample(maxwheel),
                    other_200mm_root=self.sample(second),
                    samples=[self.sample(zero(lambda t:self.depth(t)-h, collinear, flat+1))
                             for h in [0,25,50,75,100,125,150,175,180,185,190,195,200,205]])

    def support(self,radius):
        # Pulley tooth-tip radii measured separately from the two part meshes.
        large,small,guide_r = 62.811,24.811,20.
        pitch=zero(lambda phi:radius+(self.guide*rect(1,phi)).imag-guide_r,0,.15)
        theta=zero(lambda t:(self.delta(t)*rect(1,pitch)).imag-200,-115,-60)
        alpha=phase(self.tip)+asin((large-small)/abs(self.tip))
        outward=rect(1,alpha-radians(90))
        p,q=outward*large,self.tip+outward*small
        hit_x=p.real+(200-radius-p.imag)*(q-p).real/(q-p).imag
        return dict(wheel_radius_assumption_mm=radius,
                    guide_from_front_mm=[self.guide.real,self.guide.imag],
                    guide_gap_level_mm=radius+self.guide.imag-guide_r,
                    ideal_tangent_pitch_deg=degrees(pitch),
                    guide_x_behind_front_at_tangent_mm=-(self.guide*rect(1,pitch)).real,
                    theta_on_200mm_step_at_tangent_deg=theta,
                    depth_at_tangent_mm=self.depth(theta),
                    small_from_large_mm=[self.tip.real,self.tip.imag],
                    pulley_C_C_mm=abs(self.tip),pulley_C_C_deg=degrees(phase(self.tip)),
                    bare_pulley_outer_tangent_deg=degrees(alpha),
                    bare_pulley_outer_tangent_mm=abs(q-p),
                    bare_edge_ahead_of_front_at_level_200mm=hit_x)

    def animation(self,path):
        # This is a coordinate-series check, not a generic animation decoder.
        # Extract pivot matrix XYZ triples with matching saved lateral planes.
        # Reject the result unless every sample closes and mirrors on both sides.
        raw=stream(path,'ThirdPty/Animator')
        def series(z):
            zb=struct.pack('<d',z/1000)[-2:]
            points=[]
            for m in re.finditer(re.escape(zb),raw):
                i=m.start()-22
                if i<0:
                    continue
                x,y,zz=struct.unpack_from('<3d',raw,i)
                if not (abs(1000*zz-z)<1e-4 and 1e-4<abs(x)<.5 and 1e-4<abs(y)<.45):
                    continue
                point=complex(-1000*x,1000*y)-self.origin
                if abs(z)!=232.5 or point.real<0:
                    points.append(point)
            return points
        b,c,e,g,p=(series(z) for z in (-223.05,-239.55,-232.5,-203.55,-210.0))
        mirror=(series(z) for z in (223.05,239.55,232.5,203.55))
        data=[]
        for row in zip(b,c,e,g,p,*mirror,strict=True):
            theta=degrees(phase(row[0]))
            err=max(abs(x-y) for x,y in zip(row[:5],self.pose(theta)))
            mirror_error=max(abs(x-y) for x,y in zip(row[:4],row[5:]))
            data.append((theta,err,mirror_error))
        need(len(data)>10, 'too few animation samples')
        max_err=max(p[1] for p in data)
        mirror_err=max(p[2] for p in data)
        need(max_err < .001 and mirror_err < .001, 'animation coordinates do not fit geometry')
        return dict(coordinate_sets=len(data),unique_poses=len(set(round(p[0],4) for p in data)),
                    max_error_mm=max_err,mirror_error_mm=mirror_err,
                    min_depth=self.sample(min(data,key=lambda p:self.depth(p[0]))[0]),
                    max_depth=self.sample(max(data,key=lambda p:self.depth(p[0]))[0]))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('yz',type=Path)
    cli.add_argument('original',type=Path,nargs='?')
    cli.add_argument('--radius',type=float,default=76.25)
    opt=cli.parse_args()
    model=Geometry(opt.yz)
    out={'geometry':model.envelope(),'rigid_contact_model':model.support(opt.radius)}
    if opt.original:
        out['original_animation']=model.animation(opt.original)
    print(json.dumps(out,indent=2))
