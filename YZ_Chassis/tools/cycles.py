#!/usr/bin/env python3
"""Offline, longitudinal-only repeated 200 mm step and roll-off regression.

The C controller and ET08 stream remain live across all three repetitions.
The ascent is the same geometry test as yz_sim. Each descent starts from rest
on a separate rigid platform model. The wheel torques, mass, inertia, friction
and contact law are synthetic. This program never opens a hardware interface.
"""
import argparse
import csv
import ctypes as ct
import json
import math
from pathlib import Path

import mujoco as mj

R = .07625
HALF_LENGTH = .75
DT = .0005


def model(span, gx, gz, friction):
    # State origin is midway between axles. Hinge +y points nose-down.
    # Two wheels per axle collapse to one circular cross-section in this plane.
    xml = f"""
    <mujoco>
      <option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast" iterations="40"/>
      <default>
        <geom friction="{friction} .002 .0001" solref=".005 1" solimp=".93 .99 .001"
              contype="1" conaffinity="2" condim="3"/>
      </default>
      <worldbody>
        <geom name="floor" type="plane" size="3 1 .1" contype="2" conaffinity="1"/>
        <geom name="top" type="box" pos="-{HALF_LENGTH} 0 .1" size="{HALF_LENGTH} .8 .1"
              contype="2" conaffinity="1"/>
        <body name="frame">
          <inertial pos="0 0 .075" mass="12" diaginertia=".40 .45 .63"/>
          <joint type="slide" axis="1 0 0"/>
          <joint type="slide" axis="0 0 1"/>
          <joint type="hinge" axis="0 1 0"/>
          <geom name="belly" type="box" pos="0 0 .042" size=".165 .16 .052"/>
          <body name="front" pos="{span/2} 0 0">
            <joint type="hinge" axis="0 1 0" damping=".220"/>
            <geom type="sphere" name="front_wheel" size="{R}" mass="1.0"/>
          </body>
          <body name="rear" pos="{-span/2} 0 0">
            <joint type="hinge" axis="0 1 0" damping=".220"/>
            <geom type="sphere" name="rear_wheel" size="{R}" mass="1.0"/>
          </body>
          <body name="guide" pos="{span/2+gx} 0 {gz}">
            <joint type="hinge" axis="0 1 0" damping=".00015"/>
            <geom name="roller" type="sphere" size=".02" mass=".08"/>
          </body>
        </body>
      </worldbody>
    </mujoco>"""
    return mj.MjModel.from_xml_string(xml)


def descent(lib, cycle, state, friction, writer):
    start, x, span, pitch, gx, gz = state
    m = model(span, gx, gz, friction)
    d = mj.MjData(m)
    d.qpos[0] = x - 2 * HALF_LENGTH - span/2
    d.qpos[1] = R + .20
    mj.mj_forward(m, d)
    out = (ct.c_double * 4)()
    motion = False
    max_pitch = worst_contact = power = 0.
    touched = set()
    still = 0
    for step in range(1800):
        if d.body('rear').xpos[0] > .22:
            motion = True
        stick = 660 if step >= 50 and not motion else 0
        if not lib.yz_cycle_flat(stick, d.qvel[3], d.qvel[4], out):
            raise ValueError('C controller fault during descent')
        t, front, rear, w = out
        power = max(power, w)
        # Raw command to a pair of wheels. This is a simulated actuator model.
        d.qfrc_applied[3:5] = (.003 * front, .003 * rear)
        for _ in range(8):
            mj.mj_step(m, d)
            max_pitch = max(max_pitch, abs(d.qpos[2]))
            for contact in d.contact:
                pair = {m.geom(int(idx)).name for idx in contact.geom}
                if 'belly' in pair:
                    raise ValueError(f'Frame hit at {d.time:.4f} s: {pair}')
                if 'floor' in pair:
                    touched.update(pair)
                worst_contact = max(worst_contact, -contact.dist)
        fx, _, fz = d.body('front').xpos
        rx, _, rz = d.body('rear').xpos
        if not all(map(math.isfinite, [fx, fz, rx, rz, w, *d.qvel, *d.qpos])):
            raise ValueError('non-finite state')
        if writer:
            writer.writerow([cycle, int(t), *[round(float(v), 7) for v in
                             (fx, fz-R, rx, rz-R, pitch-d.qpos[2], d.qvel[0], w)]])
        stable = (motion and rx > .05 and abs(fz - R) < .002 and abs(rz - R) < .002
                  and max(abs(i) for i in d.qvel[:3]) < .02 and
                  max(abs(i) for i in d.qvel[3:5]) < .10)
        still = still + 1 if stable else 0
        if still >= 75:
            break
    else:
        raise ValueError(f'No stable landing, x={rx:.3f}, z={rz:.3f}, qvel={d.qvel}')
    if not {'front_wheel', 'rear_wheel'} <= touched or worst_contact > .006 or power > 50.001:
        raise ValueError('Missing tyre contact, excessive solver penetration or power budget')
    return dict(cycle=cycle, up_end_ms=int(start), settled_ms=int(t),
                peak_axle_tilt_deg=round(math.degrees(max_pitch), 3),
                max_solver_penetration_mm=round(worst_contact*1000, 3),
                wheel_estimate_peak_w=round(power, 3), rear_x_m=round(float(rx), 4))


def run(library, writer):
    lib = ct.CDLL(str(library.resolve()))
    lib.yz_cycle_init.argtypes = []
    lib.yz_cycle_climb.argtypes = [ct.POINTER(ct.c_double)]
    lib.yz_cycle_flat.argtypes = [ct.c_int, ct.c_double, ct.c_double, ct.POINTER(ct.c_double)]
    if not lib.yz_cycle_init():
        raise ValueError('Controller initialization failed')
    if writer:
        writer.writerow(['cycle', 'ms', 'front_x_m', 'front_rise_m', 'rear_x_m', 'rear_rise_m',
                         'pitch_rad', 'vx_mps', 'wheel_estimate_w'])
    results = []
    for n in (1, 2, 3):
        state = (ct.c_double * 6)()
        if not lib.yz_cycle_climb(state):
            raise ValueError(f'Ascent {n} failed')
        if not (.410 < state[2] < .416 and -.06 < state[3] < -.03):
            raise ValueError('Unexpected geometry at handover')
        results.append(descent(lib, n, state, .75, writer))
    return dict(model='planar synthetic coast and contact, no hardware', steps=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('library', type=Path)
    parser.add_argument('--csv', type=Path)
    opt = parser.parse_args()
    if opt.csv:
        with opt.csv.open('w', newline='') as output:
            data = run(opt.library, csv.writer(output))
    else:
        data = run(opt.library, None)
    print(json.dumps(data, indent=2, allow_nan=False))
