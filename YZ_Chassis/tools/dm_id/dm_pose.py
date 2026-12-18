"""Read-only CAN1 pose samples. Never change the motor's persistent zero."""
import math
from statistics import median
import struct

from dm_joint import RANGES

ROUNDS = 16
WORDS = ROUNDS * 4 * 6 + 5 + ROUNDS

# 2026-12-17 本车的失能实测 MIT 位置码。依次为四轮落地、工装收回、
# 伸出照片、自然下垂止挡。保留支撑变化引起的端点差异。
# 与软件限位及零偏分开。只供本车静态复查，改变装配或编码器基准后须重新采集。
LEG_REFERENCE = {7: (33965, 33987, 37505, 37527),
                 8: (30159, 30070, 26516, 26510)}
# 12 月 18 日架空自然下垂，各 1024 帧恒定。只扩大下垂识别带，
# 不改历史端点、方向、软限位或运动许可。
GROUND_REPEAT = {7: 33968, 8: 30141}
HANGING_REPEAT = {7: 37505, 8: 26521}
# 沿用 motion/yz_motion.c wheels_still 的逐轮阈值，用整个采样窗口的峰值筛查。
FIELD_ROTOR_RPM = 0.015 * (3591 / 187) * 60 / (2 * math.pi * 0.07625)


def decode(blob):
    if len(blob) != WORDS * 4:
        raise ValueError("姿态采样长度不对")
    samples = []
    offset = ROUNDS * 4 * 6 * 4
    for i, (us, valid, pm, xout, raw) in enumerate(struct.iter_unpack('<IIff8s', blob[:offset])):
        motor = 5 + i % 4
        sample = dict(id=motor, us=us, valid=valid,
                      pm=pm if valid & 1 and math.isfinite(pm) else None,
                      xout=xout if valid & 2 and math.isfinite(xout) else None)
        if valid & 4:
            pmax, vmax, tmax = RANGES[motor]
            p = int.from_bytes(raw[1:3], 'big')
            v = raw[3] * 16 + (raw[4] >> 4)
            t = (raw[4] & 15) * 256 + raw[5]
            sample.update(raw=raw.hex(), status=raw[0] >> 4, source=raw[0] & 15,
                          rad=(2 * p / 65535 - 1) * pmax,
                          rad_s=(2 * v / 4095 - 1) * vmax,
                          nm=(2 * t / 4095 - 1) * tmax)
        samples.append(sample)
    mask, *tail = struct.unpack_from(f'<{5 + ROUNDS}I', blob, offset)
    return dict(pose=samples, timeout_raw=[v if mask & (1 << i) else None
                                           for i, v in enumerate(tail[:4])],
                refresh_group_us=tail[4:])


def summarize(samples):
    if len(samples) != 4 * ROUNDS:
        raise ValueError('姿态采样不完整')
    results = []
    for idx in range(4):
        motor = 5 + idx
        rows = samples[idx::4]
        record = dict(id=motor, stable=False)
        results.append(record)
        if (any(s['id'] != motor or s['valid'] != 7 or s['source'] != motor or
                s['status'] or s['pm'] is None or s['xout'] is None for s in rows)
                or any(a['us'] >= b['us'] for a, b in zip(rows, rows[1:]))):
            continue
        for key in ('pm', 'xout', 'rad'):
            values = [s[key] for s in rows]
            record[key] = median(values)
            record[key + '_span'] = max(values) - min(values)
        record['peak_speed'] = max(abs(s['rad_s']) for s in rows)
        record['peak_pm_diff'] = max(abs(s['pm'] - s['rad']) for s in rows)
        # 静态样本筛选，不提供机械安全限位或运动许可。
        record['stable'] = (max(record[k+'_span'] for k in ('pm', 'xout', 'rad')) < .005
                            and record['peak_speed'] < .05 and record['peak_pm_diff'] < .005)
    return results


def relative_leg(motor, code):
    """12 月 18 日裸底盘失能观测。正值为下伸，不裁剪超过样本的读数。"""
    if motor not in GROUND_REPEAT or not 0 <= code <= 65535:
        raise ValueError("未知后腿或位置码超出范围")
    ground, hanging = GROUND_REPEAT[motor], HANGING_REPEAT[motor]
    sign = 1 if hanging > ground else -1
    delta = (code-ground)*sign
    span = abs(hanging-ground)
    step = math.degrees(2*RANGES[motor][0]/65535)
    return dict(ground_code=ground, hanging_code=hanging, extension_codes=delta,
                extension_deg=delta*step, observed_span_deg=span*step,
                within_observed_span=0 <= delta <= span)


def leg_observation(samples):
    """Compare disabled CAN1 observations with this chassis's two recorded poses."""
    result = []
    for motor, (ground, supported, extended, hanging) in LEG_REFERENCE.items():
        rows = samples[motor-5::4]
        codes = []
        step = 2 * RANGES[motor][0] / 65535
        for row in rows:
            raw = bytes.fromhex(row['raw'])
            if (len(raw) != 8 or raw[0] != motor or row['id'] != motor or
                    row['valid'] != 7 or row['status'] != 0 or row['source'] != motor):
                raise ValueError('后腿状态、来源或反馈长度异常')
            code = int.from_bytes(raw[1:3], 'big')
            if not math.isclose(row['rad'], (code - 32767.5) * step, abs_tol=1e-7):
                raise ValueError('后腿反馈位置码与解码值不一致')
            codes.append(code)
        if len(codes) != ROUNDS:
            raise ValueError('后腿静态反馈不完整')
        sign = 1 if hanging > ground else -1
        moved = [(code-ground)*sign for code in codes]
        span = abs(hanging-ground)
        # 端点观测带各加一个位置码，避免把既有端点样本误报为中段。
        low = sign * (supported-ground)
        high = min(sign * (v-ground) for v in (extended, HANGING_REPEAT[motor]))
        if min(moved) < -1 or max(moved) > span + 1:
            state = 'outside_or_uncertain'
        elif max(moved) <= low+1:
            state = 'ground_reference'
        elif min(moved) >= high-1:
            state = 'hanging_reference'
        elif min(moved) > low+1 and max(moved) < high-1:
            state = 'between_references'
        else:
            state = 'outside_or_uncertain'
        mid = median(moved)
        result.append(dict(id=motor, state=state, code=median(codes),
                           relative_20261218=relative_leg(motor,median(codes)),
                           from_ground_deg=math.degrees(mid * step),
                           to_hanging_deg=math.degrees((span-mid) * step)))
    return dict(scope='编码器相对两次静态观测的角度差，不代表机械间隙或可用行程',
                motion_permitted=False, legs=result)
