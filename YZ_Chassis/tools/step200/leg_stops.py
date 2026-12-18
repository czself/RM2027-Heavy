"""核算本车 7、8 号历史单轴上收后的余移和回落，保留未停稳的记录。"""
import argparse
from hashlib import sha256
import json
from math import degrees
from pathlib import Path
import struct

from evidence import readback, require, watchdog_observation
from supported import passive, release_motion, supported_samples, unpack

DEG = degrees(25 / 65535)


def measure(data):
    require(len(data) in (10368,20608), "记录长度不符")
    h = struct.unpack_from('<32I', data)
    axis = h[1]
    require(h[0] == 0x50554c31 and axis in (7, 8) and 10 <= h[5] <= (len(data)-128)//40 and
            h[6] == 1 and h[7] > 0 and h[4] in (1, 2), "记录头异常")
    direction = -1 if axis == 7 else 1
    origin = h[axis+3]
    require(0 < origin < 65535 and 0 < h[2] < 4095 and
            direction * (h[2]-2047.5) > 1, "非上收记录")
    rows = list(struct.iter_unpack('<10I', data[128:128+40*h[5]]))
    ops = [r[0] for r in rows]
    require(ops.count(6) == 1 and ops[:8] == [1,2,1,5,7,3,7,5], "缺少单次失能或前置检查")
    off = ops.index(6)
    closed = h[4] == 2
    require(1 <= h[7] <= len(rows)//2 and ops[8:off] == ([4,5]*h[7])[:off-8] and ops.count(4) == h[7] and
            ops[off+1:] == [5]*(len(rows)-off-1-2*closed) + ([2,1] if closed else []) and
            h[12] == rows[5][2] and h[14] == rows[off][2] and
            (not closed or h[17:20] == (0,0,1)), "控制与失能顺序异常")
    samples = []
    previous = 0
    missing = False
    for i,(op,submit,tx,rx,lo,hi,rlo,rhi,status,ok) in enumerate(rows):
        if op == 5:
            require((lo,hi) == (0xcc0000+axis,0), "查询目标不符")
        if not closed and i == len(rows)-1 and i > off and (tx,rx,status,ok) == (0,0,0,0):
            missing = True
            break
        require(previous < submit < tx < rx and (status,ok) == (3,1), "发送或应答时间异常")
        previous = rx
        if op in (1,2):
            v = 400 if i in (1,2) else 0
            require(lo == rlo == (0x09000000 | (0x330000 if op==1 else 0x550000) | axis)
                    and rhi == v and hi == (v if op==2 else 0), "超时寄存器应答不符")
            continue
        if op in (3,6):
            require(lo == 0xffffffff and hi == (0xfcffffff if op==3 else 0xfdffffff),
                    "使能或失能帧异常")
        if op in (4,7):
            code = h[2] if op == 4 else 2047 + (axis == 8)
            require(struct.pack('<II',lo,hi) == struct.pack('>HIH',origin,0x7ff00000,code),
                    "控制帧与试验不符")
        state,pos,speed,torque = unpack(axis, struct.pack('<II',rlo,rhi).hex())
        require(state == int(5 <= i < off) and abs(pos-origin) < 32768, "状态异常或编码器跨周")
        samples.append((rx, direction*(pos-origin), speed, torque))
    # 三个寄存器事务没有电机位置。保留失能前最后一个采样和失能确认两个不同基准。
    last,ack = samples[off-4:off-2]
    require(last[1] == direction*(h[13]-origin) and last[0] < h[14] < ack[0], "触发位置或时间不符")
    post = samples[off-2:]
    result = dict(axis=axis, sha256=sha256(data).hexdigest(), command_code=h[2],
                  active_us=h[14]-h[12], last_active_to_ack_us=ack[0]-last[0],
                  post_queries=len(post), missing_reply=missing, cleanup_seen=closed,
                  still_confirmed=False, drop_deg=None, extra_up_deg=None,
                  motion_permitted=False)
    if not post:
        require(not closed, "缺少失能复读")
        return result
    motion = release_motion(ack[0],ack[1],post)
    tail = post[-16:]
    positions = [p for _,p,_,_ in tail]
    quiet = (len(tail) == 16 and max(positions)-min(positions) <= 1 and
             all(abs(v) < .05 and abs(t) < .1 for _,_,v,t in tail) and
             motion['max_sample_gap_us'] <= 4000 and not missing)
    return dict(result, still_confirmed=quiet, observed_after_ack_us=post[-1][0]-ack[0],
                drop_deg=motion['max_drop_deg'], peak_after_ack_us=motion['peak_after_ack_us'],
                extra_up_deg=round((ack[1]+motion['extra_up_codes']-last[1])*DEG,4),
                peak_feedback_nm=round(max(abs(r[3]) for r in samples),4),
                peak_speed_rad_s=round(max(abs(r[2]) for r in samples),4))


def compare_starts(axes, lifts):
    """比较同一编码器的两次读数。正值表示本次更下垂，不能据此修正零偏。"""
    require([r['id'] for r in lifts] == [7, 8], "左右上收记录缺失或重复")
    result = {}
    for lift in lifts:
        axis = lift['id']
        lo, hi = axes[axis]['codes']
        start = lift['start']
        a, b = lift['observed_codes']
        require(0 <= lo == hi <= 65535 and 0 <= a <= start <= b <= 65535 and
                max(hi, b)-min(lo, a) < 32768, "静止起点不唯一或编码器跨周")
        delta = (lo-start)*(1 if axis == 7 else -1)
        result[axis] = dict(previous=start, current=lo, extension_delta_codes=delta,
                            extension_delta_deg=round(delta*DEG, 4),
                            previous_observed_codes=[a,b], outside_previous_span=not a <= lo <= b,
                            previous_peak_up_deg=lift['peak_deg'])
    return dict(axes=result, powered_pair_verified=False, motion_permitted=False)


def compare_capture(root, folder):
    previous = supported_samples(root/'20261217-2121-supported.Q29EBvxj')
    require(sha256((folder/'regs.bin').read_bytes()).hexdigest() == previous['register_sha256'],
            "两轮设备寄存器不一致")
    current = passive(folder, bare_20261218=True)
    return dict(compare_starts(current['axes'], previous['separate_lifts']),
                snapshot=current)


def archive(root):
    runs = []
    for path in sorted(root.glob('20261217-*/**/pulse.bin')):
        data = path.read_bytes()
        if len(data) >= 8 and struct.unpack_from('<I',data,4)[0] not in (7,8):
            continue
        readback(path.parent)
        runs.append(dict(measure(data), source=str(path.relative_to(root))))
    require(sorted(r['axis'] for r in runs) == [7]*5+[8]*3 and
            len({r['sha256'] for r in runs}) == len(runs), "两侧记录不完整或重复")
    wd = root/'20261217-175615-watchdog678.mZD1suLd'
    return dict(runs=runs, watchdog=[watchdog_observation(wd,i) for i in (7,8)],
                powered_downstroke_verified=False, motion_permitted=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('--supported-capture', type=Path, help='本车未装气弹簧时的架空静态记录目录')
    args = parser.parse_args()
    result = archive(args.archive)
    if args.supported_capture:
        result['start_comparison'] = compare_capture(args.archive, args.supported_capture)
    print(json.dumps(result,indent=2,allow_nan=False))
