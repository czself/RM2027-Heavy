"""核对本车的失能采样文件。无硬件访问，不产生使能许可。"""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dm_id"))
import dm_joint
import dm_pose


def capture(path):
    data = json.loads(path.read_text())
    if data['probe_suffix'] != '2834' or not dm_joint.assess(data)['passed']:
        raise ValueError('调试器或 CAN1 联检不符')
    if any(w['peak_abs_rpm'] >= dm_pose.FIELD_ROTOR_RPM for w in data['wheels']['ids']):
        raise ValueError('轮速超出静态范围')
    groups = data['refresh_group_us']
    if len(groups) != dm_pose.ROUNDS or not all(t > 0 for t in groups):
        raise ValueError('缺少查询时间')
    rows = data['pose']
    summary = dm_pose.summarize(rows)
    if not all(m['stable'] for m in summary):
        raise ValueError('不是完整、稳定的失能采样')
    for s in rows:
        raw = bytes.fromhex(s['raw'])
        if len(raw) != 8 or raw[0] != s['id']:
            raise ValueError('来源或状态异常')
        p = (2*int.from_bytes(raw[1:3], 'big')/65535-1)*dm_joint.RANGES[s['id']][0]
        if not math.isclose(p, s['rad'], abs_tol=1e-7):
            raise ValueError('原始位置码与解码值不符')
    return data, summary


def check(first, last, motor):
    a, sa = capture(first)
    b, sb = capture(last)
    if a['before'] != b['before'] or a['timestamp'] >= b['timestamp']:
        raise ValueError('请核对两次采样的设备参数和先后顺序')
    i = motor-5
    timeout = b['timeout_raw'][i]
    if type(timeout) is not int or not 0 <= timeout <= 0xffffffff:
        raise ValueError('超时寄存器缺失')
    delta = sb[i]['rad'] - sa[i]['rad']
    result = dict(id=motor, timeout_raw=timeout, delta_deg=math.degrees(delta),
                  delta_output_deg=math.degrees(sb[i]['xout']-sa[i]['xout']),
                  direction='未确认', motion_permitted=False)
    # 只比较同一坐标基准、不跨周的短行程。履带物理方向必须由现场独立观察。
    if motor >= 7:
        refs = dm_pose.LEG_REFERENCE[motor]
        axis = 1 if refs[3] > refs[0] else -1
        obs = [dm_pose.leg_observation(x['pose'])['legs'][motor-7] for x in (a, b)]
        if (all(o['state'] != 'outside_or_uncertain' for o in obs) and
                abs(delta) > .005 and (sb[i]['xout']-sa[i]['xout'])*delta > 0):
            result['direction'] = '向下伸出' if delta*axis > 0 else '向上收回'
    result['timeout_check'] = '读回为零' if timeout == 0 else '有计数，未证明失联退出'
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('first', type=Path)
    p.add_argument('last', type=Path)
    p.add_argument('--motor', type=int, required=True, choices=range(5, 9))
    args = p.parse_args()
    try:
        print(json.dumps(check(args.first, args.last, args.motor), ensure_ascii=False))
    except (ValueError, OSError, TypeError, KeyError, IndexError) as exc:
        p.error(str(exc))
