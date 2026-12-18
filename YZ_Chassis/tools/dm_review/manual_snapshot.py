"""离线复核 252 字节 F407 YzTrackKeys 停机快照，区分首个故障和收尾缺项。"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import struct


def require(ok, text):
    if not ok:
        raise ValueError(text)


def check_off_window(raw, cursor):
    """Recheck the retained left ring and right range after returning to WAIT."""
    def window(start):
        values = struct.unpack_from('<32H', raw, start)
        return values[cursor:] + values[:cursor]

    pos, speed = window(112), window(176)
    left, right, vl, vr, tl, tr = struct.unpack_from('<6H', raw, 56)
    low, high = (struct.unpack_from('<H', raw, off)[0] for off in (70, 74))
    anchor, minimum, maximum = struct.unpack_from('<3H', raw, 240)
    require(pos[-1] == left and speed[-1] == vl and
            anchor - 2 <= minimum <= min(pos) <= max(pos) <= maximum <= anchor + 2 and
            minimum <= anchor <= maximum and max(pos) - min(pos) <= 2 and
            abs(pos[-1] - pos[0]) <= 1 and abs(sum(pos[:16]) - sum(pos[16:])) <= 4,
            '左履带停稳位置窗口不一致')
    ordered = sorted(speed)
    require(2031 <= ordered[0] <= ordered[-1] <= 2064 and
            4094 <= ordered[15] + ordered[16] <= 4096 and
            32 * sum(v*v for v in speed) - sum(speed)**2 <= 25 * 32**2,
            '左履带停稳速度窗口不一致')
    require(low <= right <= high <= low + 1 and 2045 <= vr <= 2050 and
            2028 <= tl <= 2067 and 2028 <= tr <= 2067, '末次反馈与停稳条件不符')


def snapshot(raw, *, after_off=False):
    require(len(raw) == 252, '需要 252 字节的双履带记录')
    stage, reason = raw[16:18]
    require((stage == 1 if after_off else stage in (16, 25)) and reason <= 14,
            '需要匹配的停机记录')
    cycle, stop = struct.unpack_from('<II', raw, 20)
    rx = struct.unpack_from('<2I', raw, 40)
    changed_at = struct.unpack_from('<2I', raw, 48)
    pos = struct.unpack_from('<2H', raw, 56)
    origins = struct.unpack_from('<2H', raw, 76)
    moves = struct.unpack_from('<2I', raw, 88)
    changed, attempted, neutral, disabled, still, restored = raw[96:102]
    count, cursor, rejected = raw[246:249]
    require(all(v <= 3 for v in (changed, attempted, neutral, disabled, restored))
            and still <= 16 and count <= 32 and cursor < 32 and rejected <= 1
            and (count == 32 or cursor == count) and raw[104] == 1
            and all(v <= 1 for v in raw[104:112]), '掩码、窗口或固件布局不符')
    require(attempted and raw[106] and not neutral & ~attempted, '没有有效的履带使能尝试')
    elapsed = (cycle-stop) & 0xffffffff
    checks = []
    if neutral != attempted or raw[110]:
        checks.append('中和未确认')
    if disabled != 3:
        checks.append('失能未确认')
    else:
        require(elapsed < 0x80000000, '停机时钟异常')
        if count < 32 or rejected or still != 16:
            checks.append('停稳证据不足')
    if changed & ~restored:
        checks.append('RID9 恢复未确认')
    deadline_reached = disabled == 3 and elapsed >= 500000
    if after_off:
        # WAIT on its own is also the boot state. Only accept a completed
        # powered pair with the new firmware's full cleanup evidence.
        poll_times = [(t-stop) & 0xffffffff for t in rx]
        require(not checks and changed == attempted == restored == 3 and all(moves)
                and raw[105] and raw[109] == bool(reason) and raw[111] == (not reason)
                and not raw[250] and 0 < poll_times[0] < poll_times[1] <= elapsed,
                '关停后缺少双履带收尾证据')
        # The two RID9 restores occur after the last stop poll.
        deadline_reached = poll_times[1] >= 2000000
        check_off_window(raw, cursor)
    motors = {}
    for i in range(2):
        bit = 1 << i
        dt = (changed_at[i]-stop) & 0xffffffff
        last = (rx[i]-stop) & 0xffffffff
        motors[i+5] = dict(origin=origins[i], final=pos[i], net_codes=pos[i]-origins[i],
                           move_replies=moves[i], disabled=bool(disabled & bit),
                           restore_unconfirmed=bool(changed & ~restored & bit),
                           last_code_change_after_disable_us=dt if disabled == 3 and
                           dt <= last < 0x80000000 else None)
    return dict(stage=stage, first_reason=reason, axes=motors, stop_samples=still,
                left_samples=count, left_required=32, pending=checks,
                elapsed_to_last_cycle_us=elapsed if disabled == 3 else None,
                stop_deadline_reached=deadline_reached,
                motion_permitted=False, snapshot_sha256=sha256(raw).hexdigest())


def review(folder):
    meta = json.loads((folder/'manifest.json').read_text())
    image = (folder/'firmware.bin').read_bytes()
    require(meta['tracks_bytes'] == 252 and sha256(image).hexdigest() == meta['sha256']
            and image == (folder/'flashed.bin').read_bytes(), '固件或读回摘要不符')
    result = snapshot((folder/'after-user-motion.bin').read_bytes())
    faults = []
    for line in (folder/'events.jsonl').read_text().splitlines():
        row = json.loads(line)
        if row['event'] != 'board_stop' or row['mode'] != 1:
            continue
        s = row['boardlaststate']
        require(s['stage'] == row['stage'] == s['status'] & 255 == 16 and
                s['reason'] == row['reason'] == (s['status'] >> 8) & 255 and
                s['mode'] == s['detail'] & 255 == 1 and
                s['positions'] == [s['position'] & 65535, s['position'] >> 16],
                '事件与板上原始字段不一致')
        faults.append(s)
    require(faults and faults[-1]['reason'] == result['first_reason'] and
            faults[-1]['positions'] == [a['final'] for a in result['axes'].values()],
            '末次停机事件与板上快照不符')
    result['event_counts_by_reason'] = dict(Counter(s['reason'] for s in faults))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--after-off', action='store_true',
                        help='仅读取新版关停后待解锁的 tracks-final.bin 快照')
    args = parser.parse_args()
    result = (snapshot((args.folder/'tracks-final.bin').read_bytes(), after_off=True)
              if args.after_off else review(args.folder))
    print(json.dumps(result, ensure_ascii=False, indent=2))
