#!/usr/bin/env python3
"""Read YZ or LingBug chassis pivot positions from SolidWorks saved DisplayLists.

Run with python3 -B measure_cad.py /path/to/chassis.SLDASM [original.SLDASM].
Requires sldkit (uses the local FormaF3D installation if available). Wheel mesh checks also use NumPy.
Positions are projected to the sagittal plane in millimetres. In the assembly,
SW X increases aft, SW Y upwards and SW Z to the left. Reported angles use the
vehicle frame (forward positive, up positive, zero along the forward axis).
"""
import cmath
import json
import math
import re
import struct
import sys
from pathlib import Path

try:
    import sldkit
except ImportError:
    sys.path.append(str(Path.home() / '.local/share/forma-f3d/saved-mesh/0.3.3'))
    import sldkit


def need(ok, text):
    if not ok:
        raise ValueError(text)


def read_frames(source):
    inv = sldkit.inspect_file(source).inventory
    need(inv is not None, 'No SolidWorks stream inventory')
    block, = [e for e in inv.entries if e.path == 'Contents/DisplayLists' and e.decoded_size]
    need(block.decoded_size < 100_000_000, 'Unexpected display stream size')
    data = sldkit.extract_file(source, block.id).data
    for match in re.finditer(b'\xff\xfe\xff', data):
        p = match.end()
        if p + 4 > len(data):
            continue
        size = data[p]
        p += 1
        if size == 255:
            size, = struct.unpack_from('<H', data, p)
            p += 2
        end = p + 2 * size
        if not 12 <= size <= 450 or end + 33 > len(data):
            continue
        label = data[p:end].decode('utf-16le', errors='replace')
        if not re.match(r'^(?:YZ-底盘-A00[5-8]-)?[左右](?:后腿总装|前轮)-\d+@', label):
            continue
        # The two checked files encode rigid transforms as a one-byte rotation
        # flag, optional 3x3 doubles, then XYZ in metres and a unit scale.
        flag = data[end]
        if flag not in (0, 1) or end + 33 + flag*72 > len(data):
            continue
        r = (1,0,0,0,1,0,0,0,1)
        if flag:
            r = struct.unpack_from('<9d', data, end + 1)
            for i in range(3):
                for j in range(i, 3):
                    dot = sum(r[3*i+k] * r[3*j+k] for k in range(3))
                    need(abs(dot - (i == j)) < 1e-6, 'Non-orthogonal matrix')
        x, y, z, scale = struct.unpack_from('<4d', data, end + 1 + 72 * flag)
        need(abs(scale - 1) < 1e-7 and max(map(abs, (x, y, z))) < 3, f'Invalid display frame {label} {flag} {scale} {x} {y} {z}')
        yield label, complex(-1000*x, 1000*y), 1000*z, r


def pivots(frames):
    found = {'左': {}, '右': {}}
    for label, xy, z, _ in frames:
        root = label.split('@')[0]
        side = '左' if '左' in root else '右'
        part = label.split('/')[-1].split('@')[0]
        if 'M3508直流无刷减速电机' in part:
            k = 'E' if '后腿' in root else 'F'
        elif '后腿输出轴-' in part:
            k = 'A'
        elif '后腿摇杆轴-' in part:
            k = 'D'
        elif '碗组轴-' in part:
            k = 'B' if '碗组轴系-1@' in label else 'C'
        elif '65曲柄-' in part:
            k = 'B_control'
        elif '联轴器-' in part:
            k = 'E_control' if '后腿' in root else 'F_control'
        else:
            continue
        need((z > 0) == (side == '左'), 'Unexpected side')
        need(k not in found[side], f'Duplicate instance {side} {k}')
        found[side][k] = xy
    for side, axes in found.items():
        for q in 'BEF':
            need(abs(axes[q] - axes[q+'_control']) < .001, f'{side} {q} off axis')
    for q in 'ABCDEF':
        need(abs(found['左'][q] - found['右'][q]) < .001, f'Asymmetric joint {q}')
    return found['右']


def point(v):
    return [round(v.real, 8), round(v.imag, 8)]


def solve(axes):
    a, b, c, d, e, f = (axes[k] for k in 'ABCDEF')
    r = abs(b-a)
    u = abs(c-b)
    v = abs(c-d)
    ratio = (e-c)/(c-b)
    theta = cmath.phase(b-a)
    branch = math.copysign(1, ((c-b)/(d-b)).imag)

    def model(q):
        joint = a + cmath.rect(r, q)
        dist = abs(d-joint)
        need(abs(u-v) < dist < u+v, 'No nonsingular linkage closure')
        along = (u*u - v*v + dist*dist)/(2*dist)
        height = math.sqrt(u*u-along*along)
        elbow = joint + (d-joint)/dist * complex(along, branch*height)
        return joint, elbow, elbow+(elbow-joint)*ratio

    saved = model(theta)
    need(max(abs(x-y) for x, y in zip(saved, (b, c, e))) < .00001, 'Saved pose mismatch')
    # Stay on the observed crank-down, forward-pointing branch. This small
    # mathematical bracket isolates the nearest root, it is not a travel limit.
    lo, hi = theta-math.radians(6), theta+math.radians(6)
    def error(q):
        return model(q)[2].imag - f.imag

    need(error(lo)*error(hi) < 0, 'No nearby equal-height configuration')
    for _ in range(60):
        mid = (lo+hi)/2
        if error(mid)*error(lo) > 0:
            lo = mid
        else:
            hi = mid
    bt, ct, et = model(mid)
    need(abs(et.imag-f.imag) < 1e-6 and et.real < a.real, 'Wrong equal-height branch')
    return {
        'sw_xy_mm': {q: point(-axes[q].conjugate()) for q in 'ABCDEF'},
        'forward_up_mm_from_A': {q: point(axes[q]-a) for q in 'ABCDEF'},
        'lengths_mm': {q: round(abs(axes[q[1]]-axes[q[0]]), 8)
                       for q in ('AB', 'BC', 'CD', 'AD', 'CE', 'BE')},
        'angle_BC_to_CE_deg': round(math.degrees(cmath.phase(ratio)), 8),
        'circle_sign_in_forward_up': int(branch),
        'saved': {'angle_AB_deg': round(math.degrees(theta), 8),
                  'axle_spacing_mm': round((f-e).real, 8),
                  'rear_y_minus_front_mm': round((e-f).imag, 8)},
        'derived_equal_height': {'angle_AB_deg': round(math.degrees(mid), 8),
                                 'axle_spacing_mm': round((f-et).real, 8),
                                 'sw_xy_mm': {key: point(-q.conjugate())
                                               for key, q in zip('BCE', (bt, ct, et))}},
    }


def wheel_check(folder, frames, axes):
    """Use the actual roller envelope, not the offset SLDPRT coordinate origin."""
    import numpy as np
    local = {f.stem: f for f in folder.rglob('YZ-底盘-*.SLDPRT')}
    wheels, gears = {}, {'左': {}, '右': {}}
    for label, xy, z, rot in frames:
        name = label.split('/')[-1].split('@')[0].rsplit('-', 1)[0]
        if not name.startswith('YZ-底盘-'):
            continue
        key = name.split('-')[2]
        if key not in {'P008', 'P009', 'P045', 'P046', 'P002', 'P027'}:
            continue
        side = '左' if '左' in label.split('@')[0] else '右'
        front = '前轮' in label.split('@')[0]
        if key in {'P002', 'P027'}:
            gears[side][key] = (xy, 0)
            continue
        result = sldkit.decode_display_mesh_file(local[name])
        need(result.mesh and result.mesh.length_unit == 'millimeter', 'Unsupported mesh units')
        xyz = np.frombuffer(result.positions, dtype='<f4').reshape(-1, 3)
        xyz = xyz @ np.asarray(rot).reshape(3, 3) + [-xy.real, xy.imag, z]
        if key in {'P008', 'P009'}:
            center = (xyz.min(0) + xyz.max(0)) / 2
            shaft = complex(-center[0], center[1])
            need(abs(shaft - axes['F' if front else 'E']) < 0.01, 'Wheel not coaxial')
            need((center[2] > 0) == (side == '左'), 'Wheel on unexpected side')
            radius = np.linalg.norm(xyz[:, :2] - center[:2], axis=1).max()
            tag = side + ('前' if front else '后')
            need(tag not in wheels, 'Duplicate wheel')
            wheels[tag] = {'part': key, 'center_sw_mm': center.round(5).tolist(),
                           'radius_mm': round(float(radius), 5)}
        else:
            # Cluster the outermost tooth-tip vertices by polar angle.
            delta = xyz[:, :2] - [-xy.real, xy.imag]
            rad = np.linalg.norm(delta, axis=1)
            rim = delta[rad >= rad.max() - 0.1]
            angles = np.sort(np.arctan2(rim[:, 1], rim[:, 0]))
            gaps = np.diff(np.r_[angles, angles[0] + 2*math.pi])
            teeth = int((gaps > math.radians(3)).sum())
            gears[side][key] = (xy, teeth)
    need(len(wheels) == 4, 'Incomplete wheel set')
    for w in wheels.values():
        need(abs(w['radius_mm'] - 76.25) < 0.05, 'Recheck nominal wheel radius')
    for end in '前后':
        width = wheels['左'+end]['center_sw_mm'][2] - wheels['右'+end]['center_sw_mm'][2]
        need(abs(width-545) < 0.01, 'Recheck track width')
    for g in gears.values():
        pinion, small = g['P045']
        gear, large = g['P046']
        need((small, large) == (35, 70), 'Recheck track gears')
        need(abs(abs(gear-pinion) - 105) < 0.01, 'Gear center distance mismatch')
        need(abs(pinion-g['P002'][0]) < .01 and abs(gear-g['P027'][0]) < .01,
             'J4310 or driven pulley axis mismatch')
    return {'wheels': wheels, 'wheel_track_mm': width,
            'pinion_teeth': small, 'gear_teeth': large,
            'gear_center_distance_mm': round(abs(gear-pinion), 5)}


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    output = {}
    first = None
    for arg in sys.argv[1:]:
        source = Path(arg)
        frames = list(read_frames(source))
        positions = pivots(frames)
        if first is None:
            first = positions
        need(max(abs(first[q]-positions[q]) for q in 'ABCDEF') < .001, 'CAD versions disagree')
        report = solve(positions)
        need(abs(report['derived_equal_height']['axle_spacing_mm'] - 410.711457) < 0.01,
             'Recheck level axle spacing')
        # A standalone top assembly lacks wheel meshes. Never infer contacts from
        # motor origins alone: they lie inboard of the actual wheel centers.
        if (source.parent / '底盘').is_dir():
            report['mesh_check'] = wheel_check(source.parent / '底盘', frames, positions)
        output[source.name if source.name not in output else arg] = report
    print(json.dumps(output, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
