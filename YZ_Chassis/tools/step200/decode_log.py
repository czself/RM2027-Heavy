#!/usr/bin/env python3
"""只读取已导出的 yz_step_log 二进制。流程完成和实车验收分开报告。"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import struct
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from keyboard import STAGES, REASONS, stage_name
from dm_review.review import paired

MAGIC, SIZE, N, R = 0x595A5331, 97792, 128, 7800
HEADER, EVENT, RX = struct.Struct('<24I'), struct.Struct('<6I2i'), struct.Struct('<I8s')
MODES = {1: "双腿空载", 2: "双腿承重回落", 3: "200 mm 上阶", 4: "双腿空载先上收"}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def validate_path(events, mode):
    path = [17, 2, 18] + ([19, 20, 21, 22, 23, 24] if mode != 3 else list(range(5, 15))) + [25, 15]
    index, last, armed = -1, None, False
    for e in events:
        stage = e["stage"]
        flags = e["flags"]
        require(e['reason'] == 0, "完成记录中出现故障")
        if stage != last:
            if last == 11 and stage == 10 and mode == 3:
                require(flags & 256 and not flags & 64, "滑移后未撤销导轮确认")
                index -= 1
            else:
                index += 1
            require(index < len(path) and stage == path[index], "阶段缺失或乱序")
            if last in (10, 14, 22, 24):
                require(armed, "缺少新确认前的松键与停稳记录")
            last, armed = stage, False
        if stage in (10, 14, 22, 24):
            armed = bool(flags & 1024)
        if stage == 11:
            require(flags & 64, "收腿前无导轮承托确认")
        if stage == 15:
            require(flags & 28 == 28 and not flags & 3 and e["ack"] == 15 and e["batch"] == 7,
                    "未完成失能与静止核对")
    require(index == len(path)-1, "缺少末端检查")


def validate_replies(events, ticks, rows, history, mode):
    # One start tick, eight register transactions and then one 7/8 pair per tick.
    require(len(rows) == 2*(ticks-9) and all(r[1] == 7+i%2 for i,r in enumerate(rows)),
            "双腿应答与控制拍数或请求顺序不符")
    enable = next(e['us'] for e in events if e['stage']==2)
    refresh = next(e['us'] for e in events if e['stage']==18)
    disable = next(e['us'] for e in events if e['stage']==25)
    for side, series in enumerate(history.values()):
        stamps = [r[0] for r in rows[side::2]]
        # The 16 still polls can start later if e.g. wheel speed has not settled.
        off = next((i for i,t in enumerate(stamps) if t>disable),len(series))
        require(18 <= off <= len(series)-17 and stamps[15] <= enable < stamps[16] <= refresh
                and stamps[17] > refresh and all(r[0] < 16 for r in series[:16]+series[off:])
                and all(r[0] >= 16 for r in series[16:off]),
                "缺少连续预检、工作、失能或静止帧")
        if mode in (1, 2, 4):
            # Compare actual encoder counts before each transition. Zero offsets cancel.
            change = next(e['us'] for e in events if e['stage'] == 23)
            turn = next((i for i,t in enumerate(stamps) if t > change), off)
            require(18 < turn < off, "缺少双腿换向前后的有效反馈")
            origin, peak, end = (int.from_bytes(series[i][1:3], 'big')
                                 for i in (15, turn-1, off-1))
            sign = (-1, 1)[side] * (1 if mode == 4 else -1)
            require(sign*(peak-origin) > 0 and sign*(peak-end) > 0,
                    f"{side+7} 号去程或回程方向与试验档不符")
            if mode == 4:
                require(sign*(end-origin) > 0, f"{side+7} 号下放越过起点或未留余量")
        for name, window in (("预检与使能刷新", series[:18]), ("失能后", series[-16:])):
            pos = [int.from_bytes(r[1:3], 'big') for r in window]
            require(max(pos)-min(pos) <= 1 and all(
                abs((r[3]*16 + (r[4] >> 4))*2/4095-1)*10 < .05 and r[6] and r[7] for r in window),
                f"{name}静止反馈异常")


def pair_strokes(events, rows, mode):
    """Use common observation times for relative travel. Never combine separate runs."""
    times = {s:next(e['us'] for e in events if e['stage']==s) for s in (20,22,23,25)}
    report = {}
    for name, start, end, sign in (('outbound',20,22,-1 if mode==4 else 1),
                                    ('return',23,25,1 if mode==4 else -1)):
        # Include both replies from the control tick immediately before motion.
        before = [r for r in rows if r[0] <= times[start]][-2:]
        segment = [dict(us=t,id=i,raw=raw) for t,i,raw in
                   before+[r for r in rows if times[start] < r[0] <= times[end]]]
        try:
            require(all(bytes.fromhex(r['raw'])[0] == 16+r['id'] for r in segment),
                    "行程中收到失能回包")
            obs = paired(segment)
        except ValueError as error:
            report[name] = dict(available=False, reason=str(error))
            continue
        travel = {i:sign*a['net_extension_deg'] for i,a in obs['axes'].items()}
        report[name] = dict(available=True, direction='伸出' if sign>0 else '上收',
                            overlap_us=obs['overlap_us'], travel_deg=travel,
                            both_progressed=all(d>0 for d in travel.values()),
                            max_relative_gap_deg=obs['max_delta_difference_deg'],
                            max_gap_at_us=obs['peak_us'])
    return report


def stop_observation(events, rows, errors, missed):
    """Closing is a software decision. It does not timestamp SA or CAN TXOK."""
    closing = next((e for e in events if e['flags'] & 2), None)
    if not closing or errors:
        return None
    start = closing['us']
    last = events[-1]
    result = dict(closing_us=start, stop_source=None, active_stop_verified=False,
                  board_still_us=None, legs={})
    for axis in (7,8):
        samples = [(us,bytes.fromhex(word)) for us,i,word in rows if i==axis]
        before = [(t,v) for t,v in samples if t<=start]
        after = [(t,v) for t,v in samples if t>start]
        if not before or before[-1][1][0] != 16+axis or not after:
            continue
        if any(v[0]!=axis for t,v in after):
            continue
        ref = int.from_bytes(before[-1][1][1:3],'big')
        positions = [int.from_bytes(v[1:3],'big') for t,v in after]
        tail = after[-16:]
        quiet = (len(after)>=17 and max(positions[-16:])-min(positions[-16:])<=1 and
                 all(abs((v[3]*16+(v[4]>>4))*2-4095)*200 < 4095 and v[6] and v[7]
                     for t,v in tail))
        # A position span alone cannot rule out missing samples.
        times = [before[-1][0]]+[t for t,v in after]
        max_gap = max(b-a for a,b in zip(times,times[1:]))
        result['legs'][axis] = dict(last_enabled_age_us=start-before[-1][0],
            first_disabled_after_us=after[0][0]-start, disabled_samples=len(after),
            last_disabled_us=after[-1][0], max_gap_us=max_gap,
            peak_abs_delta_codes=max(abs(p-ref) for p in positions),
            final_delta_codes=positions[-1]-ref, last_16_quiet=quiet)
    if (not missed and last['flags'] & 15 == 12 and last['batch']==7 and last['ack']==15
            and len(result['legs'])==2 and all(
                s['last_16_quiet'] and s['max_gap_us']<=4000 and
                0<=last['us']-s['last_disabled_us']<=4000 for s in result['legs'].values())):
        result['board_still_us']=last['us']-start
    return result


def decode(data):
    require(len(data) == SIZE, "记录长度不符")
    (magic, size, mode, seq, start, state, elapsed, ticks, stage, reason, flags, count, total,
     peak, axis, errors, *extra) = HEADER.unpack_from(data)
    require(magic == MAGIC and size == SIZE and mode in MODES and seq and ticks, "记录签名或版本不符")
    require(state in (2, 3), "记录尚未结束，不读取活动缓冲区")
    require(0 < count <= N and errors & ~7 == 0 and bool(errors & 2) == (total > R),
            "长度或覆盖标志不符")
    require(stage < len(STAGES) and reason < len(REASONS) and not flags & ~2047, "状态码不符")
    watchdog, gaps, trip, missed = extra[:4], extra[4:6], *extra[6:]
    events = []
    for i in range(count):
        us, st, why, bits, kind, ack, move, loaded = EVENT.unpack_from(data, HEADER.size+i*EVENT.size)
        require((not events or us > events[-1]['us']) and us <= elapsed and st < len(STAGES)
                and why < len(REASONS) and bits <= 2047 and kind <= 7 and ack <= 15,
                f"第 {i+1} 条事件无效")
        events.append(dict(us=us, stage=st, name=stage_name(st,mode==4), reason=why, flags=bits,
                           batch=kind, ack=ack, travel_um=move, loaded_um=loaded))
    require(events[0]['stage'] == 17 and events[0]['us'] == 0, "缺少本轮预检起点")
    if not errors & 1:
        require((events[-1]['stage'], events[-1]['reason'], events[-1]['flags']) ==
                (stage, reason, flags), "末条事件与结束状态不符")
    rows, previous, gap, history = [], {}, [0, 0], {7: [], 8: []}
    for i in range(max(0, total-R), total):
        us, raw = RX.unpack_from(data, HEADER.size+N*EVENT.size+(i % R)*RX.size)
        motor, status = raw[0] & 15, raw[0] >> 4
        require(motor in (7, 8) and status in (0, 1) and (not rows or us > rows[-1][0])
                and us <= elapsed, "腿部反馈时基、状态或来源无效")
        if motor in previous:
            gap[motor-7] = max(gap[motor-7], us-previous[motor])
        previous[motor] = us
        history[motor].append(raw)
        rows.append((us, motor, raw.hex()))
    require((errors & 2 and all(a <= b for a, b in zip(gap, gaps))) or gap == gaps, "反馈间隔与原始帧不符")
    complete = state == 2 and errors == 0
    if complete:
        require(not reason and not missed and not trip and not axis and 0 < peak < 4000 and
                all(watchdog[2:] if mode != 3 else watchdog), "保护、超时或回执异常")
        require((mode in (1,4) or flags & 32) and (mode != 3 or flags & 192 == 192), "支撑或登顶确认缺失")
        validate_path(events, mode)
        validate_replies(events, ticks, rows, history, mode)
    return dict(sha256=sha256(data).hexdigest(), program=MODES[mode], seq=seq, begin_ms=start,
                elapsed_us=elapsed, ticks=ticks, stage=stage_name(stage,mode==4), reason=REASONS[reason],
                flags=flags, axis=axis, trip=trip, missing_disable_mask=missed, max_batch_us=peak,
                configured_watchdog=watchdog, all_frames=total, retained=len(rows), max_leg_gap_us=gaps,
                overflow=errors, control_completed=complete, motion_permitted=False,
                strokes=pair_strokes(events, rows, mode) if complete and mode in (1,4) else None,
                sync_verified=False,
                stop_observation=stop_observation(events,rows,errors,missed),
                step_verified=False, events=events), rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("log", type=Path)
    p.add_argument("--legs-csv", type=Path)
    args = p.parse_args()
    try:
        result, rows = decode(args.log.read_bytes())
        if args.legs_csv:
            require(not result['overflow'] and set(r[1] for r in rows) == {7, 8},
                    "有覆盖或缺侧，不能导出完整双腿记录")
            with args.legs_csv.open('x', newline='') as stream:
                w = csv.writer(stream)
                w.writerow(('us', 'id', 'raw'))
                w.writerows(rows)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result['control_completed'] else 1
    except (ValueError, OSError, struct.error) as exc:
        p.error(str(exc))


if __name__ == '__main__':
    sys.exit(main())
