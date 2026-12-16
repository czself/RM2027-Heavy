#!/usr/bin/env python3
"""Check selected YZ CAD clearances against yz_sim step CSVs, in millimetres.

Usage: check_clearance.py YZ.SLDASM /path/to/crank_gap trace.csv [trace.csv...]
Requires sw_mesh from FormaF3D, NumPy and a local build of crank_gap.cpp (FCL).
"""
from pathlib import Path
import csv, sys, io, re, struct, subprocess, json
from math import degrees, hypot, isfinite
from cmath import rect,phase
from measure_step import Geometry
sys.path.insert(0,str(Path.home()/'forma-f3d-bridge/bin'))
import sw_mesh as m
import numpy as np


def displayed_parts(path):
    kit=m.library()
    inv=kit.inspect_file(path).inventory
    entry,=[e for e in inv.entries if e.path=='Contents/DisplayLists' and e.decoded_size]
    if entry.decoded_size > 100_000_000: raise ValueError("display stream too large")
    data=kit.extract_file(path,entry.id).data
    md=m.Display(kit.decode_display_mesh_file(path))
    for tag in re.finditer(b'\xff\xfe\xff',data):
        i=tag.end()
        if i+4>len(data): continue
        size=data[i];i+=1
        if size==255:
            size,=struct.unpack_from('<H',data,i);i+=2
        end=i+size*2
        if not 12<=size<=400 or end+105>len(data): continue
        path=data[i:end].decode('utf-16le',errors='ignore')
        if not path.startswith('YZ-底盘-') or data[end] not in (0,1):continue
        r=np.eye(3) if data[end]==0 else np.array(struct.unpack_from('<9d',data,end+1)).reshape(3,3)
        x,y,z,sc=struct.unpack_from('<4d',data,end+1+data[end]*72)
        if abs(sc-1)>1e-7 or not np.allclose(r@r.T,np.eye(3)):raise ValueError(path)
        pos=np.array([x,y,z])*1000
        owner = md.owners.get(m.occurrence_path(path))
        if owner is None or not md.complete(owner):
            continue
        yield path, md, owner, r, pos


def get_meshes(path):
    out = {}
    for label, md, owner, r, pos in displayed_parts(path):
        part = label.split('/')[-1].split('@')[0]
        if not part.startswith('YZ-底盘-'): continue
        code = part[6:10]
        if code not in ('P016','P065','P050','P071','P041','P040'): continue
        x, _, z = pos
        key=code
        if code=='P071': key+='_fore' if x<0 else '_aft'
        elif code!='P050': key+='_L' if z>0 else '_R'
        if key in out:raise ValueError('invalid mesh '+key)
        xyz,_,t=md.arrays(owner)
        out[key]=(xyz@r+pos,t,pos)
    return out


def read_trace(path):
    with open(path, encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    if not rows or rows[-1]["stage"] != "done":
        raise ValueError("need complete step trace")
    height = 1000 * float(rows[-1]["front_rise_m"])
    if not 99.9 < height < 200.1:
        raise ValueError("unexpected step height")
    states = []
    for r in rows:
        values = [float(r[k]) for k in ("x_m", "front_rise_m", "pitch_rad",
                                        "left_q_rad", "right_q_rad")]
        if not all(map(isfinite, values)):
            raise ValueError("invalid pose")
        x, rise, pitch, left, right = values
        front = complex(x * 1000, rise * 1000 + 76.25)
        states.append((r["stage"], front, pitch, left, right))
    return height, states


def signed_gap(z, radius, height):
    """Circle versus lower ground and the solid quadrant of a step."""
    x, y = -z.real, z.imag - height
    obstacle = hypot(max(0, x), max(0, y)) + min(max(x, y), 0)
    return min(obstacle, z.imag) - radius


def wheel_check(cad, height, states):
    gaps = []
    for _, front, pitch, left, right in states:
        guide = front + cad.guide * rect(1, pitch)
        rear = front - cad.delta(degrees((left + right) / 2)) * rect(1, pitch)
        gaps.append((signed_gap(front, 76.25, height), signed_gap(guide, 20, height),
                     signed_gap(rear, 76.25, height)))
    low = [min(g) for g in zip(*gaps)]
    if min(low) < -0.005:
        raise ValueError(f"wheel penetration beyond CSV rounding tolerance {low}")
    return low


def link_gap(cad, pts, tris, states, height, theta0, side):
    """Clip projected P041 triangles at the step edge. Check both ground levels."""
    p = -pts[:, 0] + 1j * pts[:, 1] - cad.origin
    edges = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
    u, v = np.unique(np.sort(edges, axis=1), axis=0).T
    b0, _, e0, *_ = cad.pose(degrees(theta0))
    result = {}
    ground = np.inf
    for stage, front, pitch, left, right in states:
        b, _, e, *_ = cad.pose(degrees(left if side == "L" else right))
        pos = (p - b0) * ((e - b) / (e0 - b0)) + b
        w = front + (pos - cad.f) * rect(1, pitch)
        x, y = w.real, w.imag
        ground = min(ground, y.min())
        if x.max() < 0:
            continue
        ids = (x[u] >= 0) != (x[v] >= 0)
        i, j = u[ids], v[ids]
        cut = y[i] + x[i] / (x[i] - x[j]) * (y[j] - y[i])
        gap = min(y[x >= 0].min(), cut.min(initial=np.inf)) - height
        if min(gap, ground) < 0:
            raise ValueError(f"P041 interference on {side} at {front}, {stage}")
        result[stage] = min(result.get(stage, np.inf), float(gap))
    return dict(lower_plane_mm=float(ground), upper_plane_mm=min(result.values()), by_stage=result)


def crank_check(program, meshes, theta0, centre, angles):
    order = ["P016_L", "P016_R", "P050", "P071_fore", "P071_aft", "P065_L", "P065_R"]
    buf = io.StringIO()
    print(len(order), degrees(theta0), degrees(max(angles)), degrees(min(angles)), *centre, file=buf)
    for key in order:
        xyz, t, _ = meshes[key]
        print(key, len(xyz), len(t), file=buf)
        np.savetxt(buf, xyz, fmt="%.11f")
        np.savetxt(buf, t, fmt="%d")
    res = subprocess.run([str(program.resolve())], text=True, input=buf.getvalue(),
                         capture_output=True, timeout=120, check=True)
    pairs = []
    for line in res.stdout.splitlines():
        p, q, n, g, deg, low = line.split()
        pairs.append(dict(moving=p, fixed=q, samples=int(n), sample_min_mm=float(g),
                          at_deg=float(deg), mesh_lower_bound_mm=float(low)))
    if len(pairs) != 8:
        raise ValueError("incomplete distance checks")
    return pairs


def main(source, program, traces):
    cad = Geometry(source)
    meshes = get_meshes(source)
    for suffix in ("_L", "_R"):
        a = meshes["P040" + suffix][2][:2]
        b = meshes["P016" + suffix][2][:2]
        if abs(complex(-a[0], a[1]) - cad.origin) > 0.001 or abs(np.linalg.norm(b-a) - cad.ab) > 0.001:
            raise ValueError("pivot geometry mismatch")
        theta0 = phase(complex(a[0] - b[0], b[1] - a[1]))
    checks, angles = [], []
    for path in traces:
        h, states = read_trace(path)
        angles.extend(q for row in states for q in row[3:])
        checks.append(dict(height_mm=h, samples=len(states),
                           minimum_front_guide_rear_gap_mm=wheel_check(cad, h, states),
                           link={side: link_gap(cad, *meshes["P041_" + side][:2], states,
                                                h, theta0, side) for side in ("L", "R")}))
    return dict(traces=checks, crank=crank_check(program, meshes, theta0, a, angles))


if __name__ == "__main__":
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    print(json.dumps(main(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3:]), indent=2))
