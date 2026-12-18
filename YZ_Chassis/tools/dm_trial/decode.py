"""离线检查输入、八电机报告和连续采样。只读取已取回的原始文件。"""
import argparse
import csv
import json
import math
from pathlib import Path
import struct
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'dm_id'))
import dm_id
import dm_joint
import dm_pose


def require(condition, message):
    if not condition:
        raise ValueError(message)


def inputs(blob):
    require(len(blob) == 27060, '输入记录长度错误')
    h = struct.unpack_from('<15I', blob)
    require(h[0] == 0x53544f50 and h[5] == 0 and 0 < h[4] <= 750, '输入记录未完成或 CAN 复位异常')
    last = -1
    events = []
    for ms, sa, word, flags, breaks, age, bad, f, e in struct.iter_unpack('<7Iff', blob[60:60+36*h[4]]):
        require(last < ms <= h[3] and sa <= 3 and math.isfinite(f) and math.isfinite(e),
                '输入时序或状态无效')
        require(sa == 3 or not ((flags & 7) or f or e), '无许可时仍有输入')
        events.append(dict(ms=ms, sa=sa, word=hex(word), enabled=bool(flags & 2),
                           held=bool(flags & 4), breaks=breaks, age=age, bad=bad,
                           forward=round(f, 3), extend=round(e, 3)))
        last = ms
    return dict(radio_good=h[8], radio_bad=h[9], radio_lost=h[10], key_good=h[13],
                events=events, active_stop_verified=False)


def inspect_pose(blob):
    """Return validated transport and the stationary flags for diagnostic use."""
    cut = -4 * dm_pose.WORDS
    r = dm_id.decode_joint(blob[:cut])
    r.update(dm_pose.decode(blob[cut:]), scan_bus=1, request=None)
    health = dm_joint.assess(r)
    require(health['passed'], '，'.join(health['issues']))
    require(all(w['peak_abs_rpm'] < dm_pose.FIELD_ROTOR_RPM for w in r['wheels']['ids']),
            '四轮未保持静止')
    require(all(m['version'] == 0x30323037 for m in r['before']), '固件代码不符')
    summary = dm_pose.summarize(r['pose'])
    require(None not in r['timeout_raw'] and all(r['refresh_group_us']),
            '时间或超时寄存器记录无效')
    require(all(p['valid']==7 and p['status']==0 and p['source']==p['id']
                and p['pm'] is not None and p['xout'] is not None for p in r['pose']),
            '失能状态或角度反馈无效')
    return dict(communication=health, timeout_raw=r['timeout_raw'], summary=summary,
                observations=dm_pose.leg_observation(r['pose']), watchdog_verified=False)


def report(blob):
    result=inspect_pose(blob)
    require(all(s['stable'] for s in result['summary']), '静态姿态、时间或超时寄存器记录无效')
    return result


def capture(blob, axis, sign, static, legs_csv):
    require(len(blob) == 16428, '连续采样长度错误')
    magic, motor, direction, n, fault, peak, *tail = struct.unpack_from('<IIi7Ii', blob)
    require((motor, direction) == (axis, sign), '所选电机或方向与记录不符')
    require((magic, n, fault) == (0x595a4331, 1024, 0),
            f'采样未完成，故障 {fault}，已收 {n} 帧')
    require(tail[:4] == static['timeout_raw'], '两份记录的保护寄存器不同')
    order = 7 if not axis else axis
    times = {}
    codes = {i: [] for i in range(5, 9)}
    rows = []
    last, gap = -1, 0
    for k, (start, us, raw) in enumerate(struct.iter_unpack('<II8s', blob[44:])):
        i = 5 + (order-5+k) % 4
        require(raw[0] == i, '轴号、反馈次序或失能状态错误')
        require(last <= start < us and k//4*3000 <= start and us < (k//4+1)*3000,
                '收发时间错序或分组超时')
        p = int.from_bytes(raw[1:3], 'big')
        if i not in times:
            baseline = static['summary'][i-5]['rad']
            require(abs((p/65535-0.5)*25 - baseline) < .005, '起始姿态与报告不符')
        if i in times:
            dt = us-times[i]
            require(0 < dt <= 4000, '反馈不连续')
            gap = max(gap, dt)
            require(abs(p-codes[i][-1]) <= dm_joint.RANGES[i][1]*dt*1e-6*65535/25+2,
                    '位置跳变或跨周')
        times[i] = last = us
        codes[i].append(p)
        if i >= 7:
            rows.append((us, i, raw.hex()))
    signed = (codes[order][-1]-codes[order][0])*sign
    require((gap, signed) == (peak, tail[-1]), '复算与板端统计不一致')
    if legs_csv:
        with legs_csv.open('x', newline='') as f:
            w = csv.writer(f)
            w.writerow(('us', 'id', 'raw'))
            w.writerows(rows)
    return dict(axis=axis, sign=sign, max_gap_us=gap, signed_codes=signed,
                delta_codes={i: v[-1]-v[0] for i, v in codes.items()},
                active_motion_verified=False)


def pair_stop(blob):
    """共用一条板端微秒时钟。两份单轴记录各自通过仍不足以说明查询交错。"""
    sys.path.insert(0, str(HERE.parent / 'dm_review'))
    from review import probe, unpack
    require(len(blob)==728, '双腿失能记录长度不符')
    logs=[blob[:364],blob[364:]]
    axes=[probe(part,7+i) for i,part in enumerate(logs)]
    events=[list(struct.iter_unpack('<III8s', part[24:])) for part in logs]
    last=-1
    offsets=[]
    for k,(left,right) in enumerate(zip(*events)):
        for i,(submit,tx,rx,raw) in enumerate((left,right)):
            require(last < submit < tx < rx < 3000*(k+1), '两腿应答重叠、乱序或跨周期')
            require(abs(unpack(7+i,raw.hex())[3]) < .1 and 0 < min(raw[6:]) <= max(raw[6:]) < 40,
                    '静态力矩或温度不符')
            if not k:
                require(rx-submit < 850, '失能应答超出单轴时隙')
            last=rx
        if k:
            offsets.append(right[2]-left[2])
    return dict(axes=axes, fd_span_us=events[1][0][2]-events[0][0][0],
                fd_tx_gap_us=events[1][0][1]-events[0][0][1],
                query_rx_offset_us=[min(offsets),max(offsets)],
                active_stop_verified=False, sync_verified=False, motion_permitted=False)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('image', choices=['00-pose', '01-input', '02-pair', 'pair-stop'] +
                   [f'stop-{i}' for i in range(5, 9)] +
                   [f'observe-{i}-{d}' for i in range(5, 9) for d in ('plus', 'minus')])
    p.add_argument('folder', type=Path)
    p.add_argument('--legs-csv', type=Path)
    a = p.parse_args()
    try:
        if a.image == '01-input':
            result = inputs((a.folder / 'log.bin').read_bytes())
        else:
            result = report((a.folder / 'report.bin').read_bytes())
            if a.image == 'pair-stop' or a.image.startswith('stop-'):
                sys.path.insert(0, str(HERE.parent / 'dm_review'))
                from review import probe
                blob = (a.folder / 'stop.bin').read_bytes()
                if a.image == 'pair-stop':
                    require(result['timeout_raw']==[0]*4, '双腿联检前超时配置已变化')
                    stop = pair_stop(blob)
                    tested = stop['axes']
                else:
                    stop = probe(blob, int(a.image[-1]))
                    tested = [stop]
                rows = dm_pose.decode((a.folder/'report.bin').read_bytes()[-4*dm_pose.WORDS:])['pose']
                for i in range(5, 9):
                    codes = [int(s['raw'][2:6],16) for s in rows[i-5::4]]
                    for record in tested:
                        if i == record['id']:
                            codes.extend(record['code_range'])
                    require(max(codes)-min(codes) <= (1 if i == 5 else 0),
                            f'{i} 号失能记录与姿态不匹配')
                result['stop'] = stop
            elif a.image != '00-pose':
                axis, sign = 0, 0
                if a.image.startswith('observe-'):
                    _, idx, d = a.image.split('-')
                    axis, sign = int(idx), 1 if d == 'plus' else -1
                result['trace'] = capture((a.folder / 'trace.bin').read_bytes(),
                                          axis, sign, result, a.legs_csv)
        result['motion_permitted'] = False
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    except (OSError, ValueError, struct.error, KeyError, IndexError, ImportError) as exc:
        p.error(str(exc))


if __name__ == '__main__':
    main()
