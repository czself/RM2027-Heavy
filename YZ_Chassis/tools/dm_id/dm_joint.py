"""CAN1 静态联检。解码与验收独立于编译器和调试器。"""
import math
import struct

WORDS = 68
MAILBOX = ('attempts', 'arbitration_lost', 'tx_error', 'other', 'timeout',
           'peak_retry', 'last_terr_esr', 'max_frame_us')
RANGES = {5: (12.5, 30, 10), 6: (12.5, 30, 10), 7: (12.5, 10, 28), 8: (12.5, 10, 28)}
WHEELS = {1: '右前', 2: '左前', 3: '左后', 4: '右后'}


def decode(extra):
    if len(extra) != WORDS * 4:
        raise ValueError('联检附加报告长度不正确')
    a = struct.unpack(f'<{WORDS}I', extra)
    mb = dict(zip(MAILBOX, a[:8]))
    mb['last_terr_esr'] = hex(mb['last_terr_esr'])
    hist = dict(duration_us=a[8], overrun=a[9], other_ids=a[10], invalid=a[11], ids=[])
    for i in range(8):
        start = 12 + 7*i
        n, first, last, gap, lo, hi, peak = a[start:start+7]
        if not n:
            continue
        raw = struct.pack('<II', lo, hi)
        angle, rpm, current, temp, _ = struct.unpack('>HhhBB', raw)
        hist['ids'].append(dict(id=hex(0x201+i), count=n, esc=i+1, first_us=first,
            last_us=last, max_gap_us=gap, angle_raw=angle, rpm=rpm, peak_abs_rpm=peak,
            current_raw=current, temp_c=temp, last_bytes=raw.hex(' ')))
    return dict(mailbox=mb, wheels=hist, reply_filter='0x000')


def number(obj, name):
    n = obj[name]
    if type(n) is not int or not 0 <= n <= 0xffffffff:
        raise ValueError(f'{name} 应为无符号计数')
    return n


def assess(report):
    """仅判定本车静态通信。历史 JSON 与新采集的报告走相同的验收逻辑。"""
    try:
        return _assess(report)
    except (KeyError, IndexError, TypeError, AttributeError, struct.error) as exc:
        raise ValueError(f'不是完整的 CAN1 联检记录，缺失或异常的字段 {exc}') from exc


def _assess(r):
    if (number(r, 'scan_bus') != 1 or r['reply_filter'] != '0x000' or
            r['request'] is not None or r['after'] is not None or
            r['write_ack'] is not False or r['store_ack'] is not False):
        raise ValueError('验收仅适用于 Master 0 的 CAN1 只读联检')
    b, other = r['buses']
    if number(b, 'bus') != 1 or number(other, 'bus') != 2 or number(other, 'tx_ok') or number(other, 'tx_fail'):
        raise ValueError('联检总线记录不匹配')
    issues, wheels, dm = [], set(), set()
    if r['status'] != 'scanned' or b['loopback'] is not True or other['loopback'] is not True:
        issues.append('扫描或回环未完成')
    if number(r, 'errors'):
        issues.append('寄存器接收异常')
    m = r['mailbox']
    tx, failed = number(b, 'tx_ok'), number(b, 'tx_fail')
    lost = number(m, 'arbitration_lost')
    errors = sum(number(m, key) for key in ('tx_error', 'timeout', 'other'))
    if failed or errors or int(b['esr'], 0) or int(m['last_terr_esr'], 0):
        issues.append(f"发送失败 {failed}，TERR {m['tx_error']}，超时 {m['timeout']}，"
                      f"其他 {m['other']}，ESR {b['esr']}")
    if (number(m, 'attempts') != tx + lost + errors or number(m, 'peak_retry') > min(8, lost)
            or (lost and not m['peak_retry'])):
        issues.append('邮箱计数不一致')
    if not tx:
        issues.append('未成功发出寄存器读取请求')
    for d in r['before']:
        idx = number(d, 'id')
        if idx in dm or number(d, 'bus') != 1 or idx not in RANGES:
            issues.append(f'达妙地址重复、意外或总线不符 {idx}')
        dm.add(idx)
        limits = tuple(d[k] for k in ('pmax', 'vmax', 'tmax'))
        if (number(d, 'valid') != 3 or number(d, 'master') != 0 or number(d, 'mode') != 1 or
                not number(d, 'version') or any(type(v) not in (float, int) or
                not math.isfinite(v) or v <= 0 for v in limits) or limits != RANGES.get(idx)):
            issues.append(f'达妙 {idx} 寄存器不完整或与实测配置不符')
    # 每台至少 7 次寄存器应答，未找到的地址各探测 2 次。
    if dm == set(RANGES) and (tx < 50 or number(b, 'rx') < 28):
        issues.append('达妙读请求或应答计数不足')
    h = r['wheels']
    duration = number(h, 'duration_us')
    if duration < 1200000 or any(number(h, k) for k in ('overrun', 'other_ids', 'invalid')):
        issues.append('轮反馈采样过短、溢出或出现异常帧')
    for w in h['ids']:
        esc = number(w, 'esc')
        if esc in wheels or esc not in WHEELS or int(w['id'], 0) != 0x200 + esc:
            issues.append(f'轮电调地址重复、意外或与反馈不符 {esc}')
        wheels.add(esc)
        n, first, last, gap = (number(w, k) for k in ('count', 'first_us', 'last_us', 'max_gap_us'))
        # 本车 C620 的 1 kHz 检查窗口。首尾也计入最长缺帧时间。
        if (not 0 <= first < last <= duration or not 0 < gap <= 3000 or
                max(first, duration - last) > 3000 or not 950*duration <= n*1000000 <= 1050*duration):
            issues.append(f'轮电调 {esc} 反馈不连续或频率异常')
        raw = bytes.fromhex(w['last_bytes'])
        angle, rpm, current, temp, _ = struct.unpack('>HhhBB', raw)
        if (angle >= 8192 or (angle, rpm, current, temp) !=
                (w['angle_raw'], w['rpm'], w['current_raw'], w['temp_c']) or
                not abs(rpm) <= number(w, 'peak_abs_rpm') <= 32768):
            issues.append(f'轮电调 {esc} 反馈解码不一致')
    missing_wheels = sorted(set(WHEELS) - wheels)
    missing_dm = sorted(set(RANGES) - dm)
    if missing_wheels:
        issues.append('轮反馈缺失 ' + '、'.join(f'{WHEELS[k]} {k}' for k in missing_wheels))
    if missing_dm:
        issues.append('达妙回读缺失 ' + '、'.join(map(str, missing_dm)))
    return dict(scope='CAN1 静态通信，不验证运动或标定', passed=not issues,
                wheel_ids=sorted(wheels), dm_ids=sorted(dm), missing_wheels=missing_wheels,
                missing_dm=missing_dm, arbitration_lost=lost, issues=issues)
