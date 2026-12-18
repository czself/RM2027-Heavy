"""只读取 2834 实车记录，分开统计静态姿态、失能回包和连续双腿数据。"""
import argparse
import csv
import json
import math
import struct
from datetime import datetime
from itertools import groupby
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dm_id"))
import dm_joint
import dm_pose

DEG = math.degrees(25 / 65535)
IDS = (5, 6, 7, 8)
# 沿用本车实测的下伸方向。这里比较电机相对位移，不换算曲柄角。
LEG_SIGN = {i: 1 if refs[3] > refs[0] else -1 for i, refs in dm_pose.LEG_REFERENCE.items()}


def require(check, message):
    if not check:
        raise ValueError(message)


def unpack(axis, word):
    raw = bytes.fromhex(word)
    require(len(raw) == 8 and raw[0] & 15 == axis, "反馈长度或载荷来源异常")
    _, vmax, tmax = dm_joint.RANGES[axis]
    speed = ((raw[3] * 16 + (raw[4] >> 4)) * 2 / 4095 - 1) * vmax
    torque = (((raw[4] & 15) * 256 + raw[5]) * 2 / 4095 - 1) * tmax
    return raw[0] >> 4, int.from_bytes(raw[1:3], "big"), speed, torque


def static_record(data):
    require(data['status'] == 'scanned' and not data['errors']
            and data['write_ack'] is False and data['store_ack'] is False
            and data['reply_filter'] == '0x000', "不是本车失能采样")
    require(len(data['before']) == 4, "缺电机参数")
    for i, m in zip(IDS, data['before']):
        require((m['id'], m['bus'], m['master'], m['mode'], m['valid']) == (i, 1, 0, 1, 3)
                and (m['pmax'], m['vmax'], m['tmax']) == dm_joint.RANGES[i], "设备、模式或量程不符")
    rows = data['pose']
    require(len(rows) == 4 * dm_pose.ROUNDS, "缺失姿态样本")
    codes = {i: [] for i in IDS}
    for j, r in enumerate(rows):
        axis = IDS[j % 4]
        status, code, speed, torque = unpack(axis, r['raw'])
        require(r['id'] == r['source'] == axis and r['status'] == status == 0
                and r['valid'] == 7 and type(r['us']) is int and r['us'] >= 0, "样本失能或时间字段异常")
        for name, value in [('rad', (2*code/65535-1)*12.5), ('rad_s', speed), ('nm', torque)]:
            require(math.isclose(value, r[name], abs_tol=1e-7), f'{axis} 号 {name} 与原始帧不符')
        codes[axis].append(code)
    # 数组按 ID 存储，但实际发送顺序是 5、7、6、8。us 记录请求发起，非接收时间。
    times = [rows[j+k]['us'] for j in range(0, len(rows), 4) for k in (0, 2, 1, 3)]
    require(all(a < b for a, b in zip(times, times[1:])), "请求时间逆序或重复")
    require(all(x['stable'] for x in dm_pose.summarize(rows)), "静态窗口不稳定")
    require(len(data['timeout_raw']) == 4 and all(type(t) is int and 0 <= t < 2**32
            for t in data['timeout_raw']), "缺失超时读数")
    return codes, times


def snapshots(paths):
    previous = None
    device = None
    codes = {i: [] for i in IDS}
    gaps, intervals, files = [], [], []
    require(paths, "需要至少一个静态记录")
    for path in paths:
        a = json.loads(path.read_text())
        stamp = datetime.fromisoformat(a['timestamp'])
        require(stamp.tzinfo and (previous is None or stamp > previous), "采集顺序有误")
        previous = stamp
        require(a['probe_suffix'] == '2834' and a['capture_ok'] is True
                and dm_joint.assess(a)['passed'], "静态通信或记录不符合要求")
        require(device is None or device == a['before'], "设备参数发生变化")
        device = a['before']
        batch, times = static_record(a)
        for i in IDS:
            codes[i].extend(batch[i])
        gaps.extend(b-a for a,b in zip(times[1::4], times[3::4]))
        intervals.extend(b-a for a,b in zip(times, times[4:]))
        files.append(dict(file=path.name, timestamp=a['timestamp'], timeout_raw=a['timeout_raw'],
                          median_codes=[median(batch[i]) for i in IDS]))
    return dict(kind='disabled_snapshots', files=files, samples_per_axis=len(codes[5]),
                code_ranges={i: [min(v), max(v)] for i,v in codes.items()},
                leg_query_offset_us=[min(gaps),max(gaps)],
                same_axis_query_interval_us=[min(intervals),max(intervals)],
                motion_permitted=False, limit='仅覆盖各次采集窗口，窗口间运动、履带物理方向、主动伸收、同步和承载均未验证')


def stop_report(path):
    data = json.loads(path.read_text())
    codes, _ = static_record(data)
    require(data['fd_count'] == 4 and data['post_valid'] is True and len(data['stop_test']) == 4,
            "失能帧或后续回读不完整")
    replies = {}
    previous = 0
    for axis, r in zip((5, 7, 6, 8), data['stop_test']):
        status, code, _, _ = unpack(axis, r['frame'])
        post = bytes.fromhex(r['after'])
        require(r['id'] == axis and r['rir'] == 0 and r['dlc'] == 8 and status == 0 and
                len(post) == 4 and post[0] == axis, "失能回复来源或状态异常")
        require(int(r['tsr'],16) & 15 == 3 and 0 < r['tx_us'] <= r['rx_us']
                <= r['elapsed_us'] - previous, "发送完成标志或时间异常")
        previous = r['elapsed_us']
        replies[axis] = dict(reply_us=r['rx_us'], before_code=median(codes[axis]),
                             reply_code=code, after_code=int.from_bytes(post[1:3], 'big'))
    return dict(kind='already_disabled', axes=replies, total_us=previous,
                active_stop_verified=False, motion_permitted=False,
                limit='失能前已经处于状态 0。回复延迟无法代替停稳时间或停机距离。')


def probe(blob, expected):
    """Decode the F407 StopLog directly, independent of the board's summary flags."""
    require(len(blob) == (6+17*5)*4, "StopLog 记录长度异常")
    axis, phase, count, off, still, faults = struct.unpack_from('<6I', blob)
    require(axis == expected and axis in IDS, "单轴编号不符")
    require((phase, count, off, still, faults) == (4, 16, 1, 1, 0),
            f"单轴记录未完成，阶段 {phase}，独立查询数 {count}，故障 {faults}")
    events = list(struct.iter_unpack('<III8s', blob[24:]))
    previous = -1
    codes, delays, gaps, speeds = [], [], [], []
    for i, (submit, tx, rx, raw) in enumerate(events):
        require(previous < submit < tx < rx and rx-submit < 2500, f"第 {i} 次收发顺序或延迟异常")
        status, code, speed, _ = unpack(axis, raw.hex())
        require(status == 0 and abs(speed) < 0.05, f"第 {i} 次状态或速度不符")
        if i:
            require(submit//1000 > events[0][1]//1000 and submit >= 3000*i, "过早查询")
            delays.append(rx-submit)
            speeds.append(abs(speed))
        if i > 1:
            gaps.append(rx-previous)
            require(rx-previous <= 4000 and 0 < rx//1000-previous//1000 <= 4, "板端反馈节拍不连续")
        previous = rx
        codes.append(code)
    require(max(codes)-min(codes) <= (1 if axis == 5 else 0), "独立回读期间位置码变化超限")
    return dict(kind="disabled_probe", id=axis, code=codes[0], queries=len(delays),
                code_range=[min(codes),max(codes)],
                direct_rx_us=events[0][2]-events[0][0],
                tx_to_direct_rx_us=events[0][2]-events[0][1],
                query_delay_us=[min(delays), max(delays)],
                query_rx_gap_us=[min(gaps),max(gaps)], peak_abs_rad_s=max(speeds),
                sample_span_us=events[-1][2]-events[1][2],
                active_stop_verified=False, motion_permitted=False,
                limit="失能静态查询，未测带动力停机。时间差由此次记录直接计算。")


def radio(folder):
    """This capture stores transport flags, not all of the stick channels."""
    blob = (folder/'board-only/rx-live/details.bin').read_bytes()
    require(len(blob) == 25600, "遥控记录长度异常")
    n = struct.unpack_from('<I', blob)[0]
    require(1 < n < 3100, "空记录或采样缓存已满")
    frames = list(struct.iter_unpack('<II', blob[4:4+n*8]))
    require(all(a[0] <= b[0] for a, b in zip(frames, frames[1:])), "遥控时间逆序")
    require(all(word in (0x1900000f, 0x1900040f) for _,word in frames),
            "记录含其他帧类型或错误，需要单独复核")
    clean = [t for t,word in frames if not word & 1024]
    require(len(clean) >= 2, "有效接收间隔不足")
    groups = [sum(1 for _ in seq) for lost,seq in
              groupby(frames, lambda r: bool(r[1] & 1024)) if lost]
    transitions = {}
    for name in ('sa-live', 'sa-live/second', 'board-only/sa-check', 'board-only/rx-live'):
        a = json.loads((folder/name/'events.json').read_text())
        require(a['probe_suffix'] == '2834' and a['can_reset_check'] == 0, "输入采集范围不符")
        events = a['events']
        require(events and all(a['ms'] < b['ms'] for a,b in zip(events,events[1:])),
                "事件不连续或逆序")
        transitions[name] = [dict(ms=b['ms'], sa_prev=a['sa'], sa_next=b['sa'], held=a['held'])
                             for a,b in zip(events,events[1:]) if a['enabled'] and not b['enabled']]
    return dict(scope='board-only/rx-live/details.bin', duration_ms=frames[-1][0]-frames[0][0],
                received=n, frame_lost=sum(groups), consecutive_lost_max=max(groups, default=0),
                lost_groups=len(groups), two_frame_lost_groups=groups.count(2),
                max_clean_gap_ms=max(b-a for a,b in zip(clean,clean[1:])),
                disabled_transitions=transitions, active_stop_verified=False, motion_permitted=False)


def _series(rows):
    """One short capture on a common microsecond clock. Never stitch separate poses."""
    legs = {7: [], 8: []}
    for r in rows:
        axis, us = int(r['id']), int(r['us'])
        require(axis in legs and us >= 0, "仅接受左右腿的本次连续记录")
        status, code, speed, torque = unpack(axis, r['raw'])
        require(status in (0, 1), "电机反馈故障")
        series = legs[axis]
        if series:
            dt = us - series[-1][0]
            require(0 < dt <= 4000, "同轴反馈重复、逆序或间隔超过 4 ms，不插值")
            # 4340 本车 VMAX=10 rad/s。加两个编码器量化格作为舍入余量。
            require(abs(code - series[-1][1]) <= dm_joint.RANGES[axis][1]*dt*1e-6*65535/25 + 2,
                    "位置跨周、反馈跳变或时间基准不符")
        series.append((us, code, status, speed, torque))
    require(all(len(v) >= 2 for v in legs.values()), "缺少左右腿连续反馈")
    return legs


def paired(rows, hold=None, release=None, *, bare_20261218=False):
    """Only relative encoder displacement is comparable without calibrated crank zeros."""
    return _aligned(_series(rows), hold, release, bare_20261218=bare_20261218)


def _aligned(legs, hold, release, *, bare_20261218=False):
    from bisect import bisect_left
    clocks = {i: [s[0] for s in v] for i,v in legs.items()}
    start = max(t[0] for t in clocks.values())
    end = min(t[-1] for t in clocks.values())
    require(start < end, "双腿无重叠记录")
    if hold is not None:
        require(start <= hold[0] < hold[1] <= end, "承重观察区间超出记录")
    if release is not None:
        require(start < release < end and (not hold or hold[1] <= release), "回落起点无效")

    def position(i, us):
        j = bisect_left(clocks[i], us)
        t1, p1 = legs[i][j][:2]
        if t1 == us:
            return p1
        t0, p0 = legs[i][j-1][:2]
        return p0 + (p1-p0)*(us-t0)/(t1-t0)

    times = sorted({t for seq in clocks.values() for t in seq if start <= t <= end})
    codes = {i: [position(i,t) for t in times] for i in legs}
    travel = {i: [LEG_SIGN[i]*(p-v[0])*DEG for p in v] for i,v in codes.items()}
    skew = [abs(a-b) for a,b in zip(travel[7], travel[8])]
    axes = {}
    for i, samples in legs.items():
        samples = [s for s in samples if start <= s[0] <= end]
        require(len(samples) >= 2, "共同区间内同轴样本不足")
        v = travel[i]
        stats = dict(net_extension_deg=v[-1], extension_span_deg=max(v)-min(v),
                     peak_abs_speed_rad_s=max(abs(s[3]) for s in samples),
                     peak_abs_feedback_nm=max(abs(s[4]) for s in samples),
                     enabled_samples=sum(s[2] for s in samples), samples=len(samples))
        if hold is not None:
            section = [s for s in samples if hold[0] <= s[0] <= hold[1]]
            require(len(section) >= 2, "承重观察区间内采样不足")
            stats['hold_drift_deg'] = LEG_SIGN[i]*(position(i,hold[1])-position(i,hold[0]))*DEG
            stats['hold_peak_abs_feedback_nm'] = max(abs(s[4]) for s in section)
        if release is not None:
            after = [s for s in samples if release < s[0] <= end]
            require(len(after) >= 2, "回落观察区间内采样不足")
            delta = [LEG_SIGN[i]*(position(i,t)-position(i,release))*DEG for t in times if t > release]
            stats['after_release_delta_deg'] = delta[-1]
            stats['after_release_peak_abs_deg'] = max(map(abs,delta))
            stats['after_release_peak_abs_rad_s'] = max(abs(s[3]) for s in after)
        axes[i] = stats
    result = dict(kind='paired_relative_displacement', overlap_us=[start,end], axes=axes,
                max_delta_difference_deg=max(skew), peak_us=times[skew.index(max(skew))],
                hold_us=hold, release_us=release, load_verified=False, motion_permitted=False,
                limit='时间对齐的相对行程差，未校正绝对初始角差。承重需独立载荷记录，停稳和回落需现场复核。')
    if bare_20261218:
        result['bare_20261218'] = _reference_gap(times, codes, legs)
    return result


def _reference_gap(times, codes, legs):
    """Report signed reference gaps, keeping the two observed spans independent."""
    axes, extension, remaining = {}, {}, {}
    for axis, values in codes.items():
        ground = dm_pose.GROUND_REPEAT[axis]
        hanging = dm_pose.HANGING_REPEAT[axis]
        span = (hanging-ground)*LEG_SIGN[axis]
        require(span > 0, "安装方向与端点次序不符")
        extension[axis] = [(v-ground)*LEG_SIGN[axis] for v in values]
        remaining[axis] = [span-v for v in extension[axis]]
        # Count raw excursions even in the unpaired leading or trailing samples.
        excursions = [s[0] for s in legs[axis] if not 0 <= (s[1]-ground)*LEG_SIGN[axis] <= span]
        axes[axis] = dict(ground_code=ground, hanging_code=hanging, span_codes=span,
                          start_extension_deg=extension[axis][0]*DEG,
                          end_extension_deg=extension[axis][-1]*DEG,
                          end_to_hanging_deg=remaining[axis][-1]*DEG,
                          outside_samples=len(excursions),
                          first_outside_us=excursions[0] if excursions else None)

    def gap(values):
        signed = [(a-b)*DEG for a,b in zip(values[7], values[8])]
        peak = max(range(len(times)), key=lambda k: abs(signed[k]))
        return dict(start_deg=signed[0], end_deg=signed[-1],
                    peak_abs_deg=abs(signed[peak]), peak_us=times[peak])

    return dict(axes=axes, extension_left_minus_right=gap(extension),
                remaining_left_minus_right=gap(remaining),
                sync_verified=False, motion_permitted=False,
                limit='仅限本车未装后气弹簧的原编码器基准。剩余角指距下垂样本的编码器角差，不能作为可走行程或绝对角。')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='mode', required=True)
    sub.add_parser('pose').add_argument('files', type=Path, nargs='+')
    sub.add_parser('fd').add_argument('file', type=Path)
    sub.add_parser('sa').add_argument('folder', type=Path)
    single = sub.add_parser('probe')
    single.add_argument('file', type=Path)
    single.add_argument('--id', type=int, choices=IDS, required=True)
    pair = sub.add_parser('legs')
    pair.add_argument('file', type=Path)
    pair.add_argument('--hold-us', type=int, nargs=2)
    pair.add_argument('--release-us', type=int)
    pair.add_argument('--bare-20261218', action='store_true', help='比较本车裸底盘各侧落地与下垂参考')
    opts = p.parse_args()
    try:
        if opts.mode == 'pose':
            result = snapshots(opts.files)
        elif opts.mode == 'fd':
            result = stop_report(opts.file)
        elif opts.mode == 'probe':
            result = probe(opts.file.read_bytes(), opts.id)
        elif opts.mode == 'sa':
            result = radio(opts.folder)
        else:
            with opts.file.open(newline='') as f:
                result = paired(csv.DictReader(f), opts.hold_us, opts.release_us,
                                bare_20261218=opts.bare_20261218)
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError,
            AttributeError, struct.error, csv.Error) as exc:
        p.error(str(exc))


if __name__ == '__main__':
    main()
