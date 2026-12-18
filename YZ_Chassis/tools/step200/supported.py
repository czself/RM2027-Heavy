"""复核 12 月 17 日架空短测记录。只处理文件，不产生运动许可。"""
from hashlib import sha256
import math
import struct
import sys

from evidence import checked, doc, raw, readback, require, TOOLS

sys.path.insert(0, str(TOOLS))
from dm_review.review import paired, unpack


def sa_drops(events, data):
    """本车 SB/SC/SD 下位。仅接受正常上位、下拨过渡、下位组成的完整记录。"""
    require(len(data) == 48004, "遥控采样区长度不符")
    count, = struct.unpack_from('<I', data)
    require(0 < count < 4000, "遥控采样为空或可能截断")
    rx = [(t, word & 65535, word >> 16, flag)
          for t, word, flag in struct.iter_unpack('<3I', data[4:4+12*count])]
    require(all(a[0] < b[0] for a, b in zip(rx, rx[1:])), "接收时钟异常")
    require(all(not e['held'] and not e['forward'] and not e['extend'] and
                int(e['word'], 16) & 0xffffff in (0, 2048) for e in events), "夹杂其他输入")
    drops = []
    for a, b in zip(events, events[1:]):
        if not a['enabled'] or b['enabled']:
            continue
        require(a['sa'] == 3 and b['sa'] in (0, 2) and b['age'] < 100 and
                int(b['word'], 16) & 2048 and b['breaks'] == a['breaks']+1,
                "键鼠主动关停或超时，不能归因于 SA")
        i = next((i for i, r in enumerate(rx) if 0 <= b['ms']-r[0] <= 4), None)
        require(i and rx[i-1][1:] == (1493, 151, 1) and rx[i][1:] == (823, 151, 1),
                "没有干净的下拨沿，可能由丢帧触发")
        j = i
        while j < len(rx) and rx[j][1:] == (823, 151, 1):
            j += 1
        require(j < len(rx) and rx[j][1:] == (151, 151, 1) and
                all(rx[k][0]-rx[k-1][0] <= 20 for k in range(i, j+1)), "下位记录不连续")
        drops.append(dict(first_transition_ms=rx[i][0], locked_ms=b['ms'],
                          delay_ms=b['ms']-rx[i][0], down_ms=rx[j][0]))
    require(drops and not events[-1]['enabled'], "缺少完整关停")
    return drops


def passive(folder, *, bare_20261218=False):
    report = checked('00-pose', folder)
    require(report['communication']['passed'] and report['timeout_raw'] == [0]*4,
            "八轴通信或超时参数不符")
    trace = raw(folder/'trace.bin')
    require(len(trace) == 65544 and struct.unpack_from('<II', trace) == (4096, 0),
            "静态采样缺失或中断")
    legs, samples, prev = [], {i: [] for i in range(5, 9)}, 0
    for n, (start, us, data) in enumerate(struct.iter_unpack('<II8s', trace[8:])):
        axis = 5 + n % 4
        require(prev <= start < us and us-start < 1800 and data[0] == axis, "采样顺序或失能状态不符")
        prev = us
        _, pos, velocity, _ = unpack(axis, data.hex())
        samples[axis].append((us, pos, velocity))
        if axis >= 7:
            legs.append(dict(id=axis, us=us, raw=data.hex()))
    summary = {}
    for axis, rows in samples.items():
        t, pos, vel = zip(*rows)
        gap = max(b-a for a, b in zip(t, t[1:]))
        require(gap <= 4000, "同轴采样间隔超限")
        summary[axis] = dict(codes=[min(pos), max(pos)], max_gap_us=gap,
                             speed_outliers=sum(abs(v) >= .05 for v in vel), samples=len(pos))
    return dict(axes=summary, paired_idle=paired(legs, bare_20261218=bare_20261218),
                trace_sha256=sha256(trace).hexdigest())


def ground_angles(axes, reference, profile):
    """按两种照片估角分别检查共同收回角的必要条件，不求控制零偏。"""
    raised = math.degrees(profile['cad_raised_rad'])
    tol = math.degrees(profile['home_tol_rad'])
    require(profile['mode'] == 3 and -180 < raised < 0 and 0 < tol < 1,
            "上阶几何或收回容差不符")
    legs = reference['legs']
    require([(r['id'], r['sign']) for r in legs] == [(7, -1), (8, 1)],
            "腿号或安装方向不符")
    entries = []
    for r in legs:
        axis, sign = r['id'], r['sign']
        lo, hi = axes[axis]['codes']
        require(0 <= lo == hi <= 65535, "落地位置不唯一")
        p = lo*25/65535-12.5
        extension = math.degrees(sign*(r['ground_encoder_rad']-p))
        span = math.degrees(sign*(p-r['stop_pose_encoder_rad']))
        require(abs(extension) < 1 and 0 < span < 180 and
                abs(span+extension-r['encoder_travel_magnitude_deg']) < 1e-5,
                "收回参考或止挡行程不符")
        entries.append(dict(axis=axis, extension_deg=extension, to_observed_stop_deg=span))
    estimates = {}
    for key in ('ground_photo_estimate_deg', 'ground_from_second_pose_deg'):
        q = [r[key]-e['extension_deg'] for r,e in zip(legs, entries)]
        require(all(raised < v < 0 for v in q), "估角超出几何区间")
        gap = abs(q[0]-q[1])
        estimates[key] = dict(ground_deg=q, difference_deg=gap, common_home_possible=gap < 2*tol,
                              estimated_travel_deg=[v-raised for v in q])
    return dict(legs=entries, strict_max_difference_deg=2*tol, estimates=estimates,
                zero_verified=False, limits_verified=False, motion_permitted=False)


def ground_review(folder, reference, profile):
    snapshot = passive(folder)
    require(sha256(raw(reference)).hexdigest() ==
            'a4c01392c7dd1c6ad7638c7344c3fd4b2f77f4e41535e1afdf0381f7535f3e3b',
            "非本车 12 月 17 日落地参考")
    require(snapshot['trace_sha256'] ==
            '0b1ff9507a2ba4b306e8d59015b867b4dbeb6ef882d030f6220b9397a403ed9f' and
            sha256(raw(folder/'regs.bin')).hexdigest() ==
            'ec88111b3eff8aaa695a0e6dfb1fd53f44ceb8d2925980b8656123bae2b66463',
            "非本车 12 月 18 日落地样本")
    result = ground_angles(snapshot['axes'], doc(reference), profile)
    return dict(**result, snapshot=snapshot, rid9=[0]*4, powered_pair_verified=False)


def release_motion(ack_us, ack_codes, polls):
    """Compare observed retraction with the subsequent low point, in time order."""
    require(bool(polls), "失能后没有独立采样")
    previous=peak_at=ack_us
    peak=ack_codes
    max_drop=gap=0
    drop_at=None
    for rx, pos, _, _ in polls:
        require(rx>previous, "失能后采样时间重复或倒序")
        gap=max(gap,rx-previous)
        previous=rx
        if pos>peak:
            peak,peak_at=pos,rx
        if peak-pos>max_drop:
            max_drop=peak-pos
            drop_at=rx-ack_us
    return dict(at_ack_codes=ack_codes, extra_up_codes=peak-ack_codes,
                peak_after_ack_us=peak_at-ack_us, max_drop_codes=max_drop,
                max_drop_deg=round(math.degrees(max_drop*25/65535),4),
                max_drop_after_ack_us=drop_at, max_sample_gap_us=gap)


def up(folder, axis, before, after):
    readback(folder)
    run = doc(folder/'execution.json')
    digest = sha256(raw(folder/'ram.bin')).hexdigest()
    require(run['binary_sha256'] == digest == doc(folder/'manifest.json')['sha256'] and
            run['process_exit_code'] == 0 and run['can_off_marker'] and not run['flash_written'],
            "镜像执行记录不符")
    data = raw(folder/'pulse.bin')
    require(len(data) == 20608, "短测记录长度不符")
    h = struct.unpack_from('<32I', data)
    direction = -1 if axis == 7 else 1
    require(h[:5] == (0x50554c31, axis, 1829 if axis == 7 else 2266, 42000, 2)
            and h[5] <= 512 and h[6] == 1 and 1 <= h[7] <= 14 and h[15] == 16 and
            h[17:20] == (0, 0, 1) and not any(h[29:]), "单轴序号、次数、时限或收尾异常")
    entries = list(struct.iter_unpack('<10I', data[128:128+40*h[5]]))
    ops = [e[0] for e in entries]
    require(ops.count(6) == 1, "失能命令缺失或重复")
    off = ops.index(6)
    require(ops[:8] == [1,2,1,5,7,3,7,5] and ops[8:off] == ([4,5]*14)[:off-8]
            and ops.count(4) == h[7] and len(entries)-off >= 19 and
            all(op == 5 for op in ops[off+1:-2]) and ops[-2:] == [2,1], "指令顺序错误")
    start, previous = h[axis+3], 0
    readings, polls = [], []
    at_ack=None
    require(before[axis]['codes'] == [start]*2 and before[15-axis]['codes'] == after[15-axis]['codes'],
            "起点不符或另一侧净位置改变")
    for i, (op, submit, tx, rx, lo, hi, rlo, rhi, flags, ok) in enumerate(entries):
        require(previous < submit < tx < rx and rx-submit < 1800 and flags == 3 and ok == 1,
                "请求应答顺序或发送状态异常")
        previous = rx
        if op in (1, 2):
            value = 400 if i in (1, 2) else 0
            require(lo == rlo == (0x09000000 | (0x330000 if op == 1 else 0x550000) | axis)
                    and rhi == value and hi == (value if op == 2 else 0), "RID 9 写回或复读不符")
            continue
        if op in (3, 6):
            require(lo == 0xffffffff and hi == (0xfcffffff if op == 3 else 0xfdffffff),
                    "使能或失能载荷错误")
        elif op == 5:
            require((lo, hi) == (0xcc0000+axis, 0), "查询指向其他电机")
        else:
            code = h[2] if op == 4 else (2047 if axis == 7 else 2048)
            require(struct.pack('<II', lo, hi) == struct.pack('>HIH', start, 0x7ff00000, code),
                    "短测指令不符")
        word = struct.pack('<II', rlo, rhi)
        state, pos, speed, torque = unpack(axis, word.hex())
        require(state == int(5 <= i < off) and 0 < min(word[6:]) <= max(word[6:]) < 40,
                "失能状态或温度不符")
        delta = direction*(pos-start)
        if i < off:
            require(delta >= -1 and (delta < 16 or i == off-1) and abs(speed) < .6 and
                    abs(torque) < 4, "方向或速度、力矩超限")
        if i == off:
            at_ack=delta
        if i > off:
            polls.append((rx, delta, speed, torque))
        readings.append(delta)
    fc, fd, ack = entries[5][2], entries[off][2], entries[off][3]
    require(at_ack is not None, "没有失能回包位置")
    require(h[12] == fc and h[14] == fd and fd-fc <= 45000 and polls[-1][0]-ack <= 500000,
            "超出实车试验时间窗口")
    tail = polls[-16:]
    p = [x[1] for x in tail]
    require(max(p)-min(p) <= 1 and all(abs(v) < .05 and abs(t) < .1 for _, _, v, t in tail)
            and all(b[0]-a[0] <= 4000 for a, b in zip(tail, tail[1:])), "未获得连续静止样本")
    final = start+direction*p[-1]
    require(after[axis]['codes'] == [final]*2, "事后独立位置复读不一致")
    trigger = direction*(h[13]-start)
    require(trigger == readings[off-4] and
            ((h[16] == 2 and trigger >= 16) or (h[16] == 1 and trigger < 16 and h[7] == 14)),
            "退出原因与位移或指令数不符")
    deg = math.degrees(25/65535)
    peak = max(readings)
    require(1 <= peak <= 32 and p[-1] >= -1, "上收方向或峰值异常")
    # 包括失能后的回落，不能只看起点和最后一帧。
    codes = [start+direction*v for v in readings]
    return dict(id=axis, start=start, end=final, peak_codes=peak, peak_deg=round(peak*deg, 4),
                observed_codes=[min(codes), max(codes)],
                return_deg=round((peak-p[-1])*deg, 4), active_commands=h[7], threshold_codes=16,
                reached_threshold=trigger >= 16, active_codes=trigger, fc_to_fd_us=fd-fc,
                ack_to_last_quiet_us=tail[-1][0]-ack, post_polls=len(polls),
                after_disable=release_motion(ack,at_ack,polls),
                pulse_sha256=sha256(data).hexdigest(), complete_stroke_verified=False)


def supported_samples(root):
    dirs = [root/p for p in ('static01', 'static07', 'static08')]
    regs = raw(dirs[0]/'regs.bin')
    require(len(regs) == 1028 and struct.unpack_from('<I',regs) == (128,) and
            regs[4:516] == regs[516:] and
            all(raw(p/'regs.bin') == regs for p in dirs), "寄存器前后记录不一致")
    items = list(struct.iter_unpack('<II', regs[4:516]))
    require(len({key for key,value in items}) == 64 and
            all((0x09330000+i,0) in items for i in range(5,9)), "超时值未恢复")
    snapshots = [passive(p) for p in dirs]
    lifts = [up(root/f'up{i+7}', i+7, snapshots[i]['axes'], snapshots[i+1]['axes'])
             for i in range(2)]
    folder = root/'sa-build/input2'
    inputs = checked('01-input', folder)
    drops = sa_drops(inputs['events'], raw(folder/'raw.bin'))
    require(len(drops) == 4, "缺少本轮四次拨杆记录")
    return dict(poses=snapshots, separate_lifts=lifts, sa_input=drops, final_rid9=[0]*4,
                register_sha256=sha256(regs).hexdigest(), active_stop_verified=False,
                powered_pair_verified=False, step_verified=False, motion_permitted=False)
