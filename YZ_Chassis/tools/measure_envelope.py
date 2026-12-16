#!/usr/bin/env python3
"""Visible YZ chassis-only dimensions with the saved axles on level ground."""
from pathlib import Path
from cmath import phase
from math import cos, sin
import json
import sys
import numpy as np
from check_clearance import displayed_parts
from measure_cad import pivots, read_frames


def envelope(path):
    axes = pivots(list(read_frames(path)))
    front = axes['F']
    angle = -phase(front - axes['E'])
    c, s = cos(angle), sin(angle)
    bounds = {}
    for label, display, owner, rotation, pos in displayed_parts(path):
        xyz, _, _ = display.arrays(owner)
        xyz = xyz @ rotation + pos
        x, z = -xyz[:, 0] - front.real, xyz[:, 1] - front.imag
        projected = np.column_stack((x*c-z*s, xyz[:, 2], 76.25+x*s+z*c))
        if not np.isfinite(projected).all():
            raise ValueError('non-finite mesh')
        bounds[label] = (projected.min(axis=0), projected.max(axis=0))
    if not bounds:
        raise ValueError('no complete visible chassis meshes')
    result = {'visible_parts': len(bounds), 'pitch_rad': angle, 'front_axle_height_mm': 76.25}
    for col, axis in enumerate(('length', 'width', 'height')):
        extrema = []
        for i, choose in enumerate((min, max)):
            val, label = choose((pair[i][col], name.split('/')[-1].split('@')[0])
                                for name, pair in bounds.items())
            extrema.append(dict(mm=round(float(val), 4), part=label))
        dimension = extrema[1]['mm'] - (extrema[0]['mm'] if axis != 'height' else 0)
        result[axis] = dict(mm=round(dimension, 3), limits=extrema)
    return result


if __name__ == '__main__':
    print(json.dumps(envelope(Path(sys.argv[1])), indent=2, ensure_ascii=False))
