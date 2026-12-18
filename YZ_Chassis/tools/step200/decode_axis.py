#!/usr/bin/env python3
"""读取 SRAM 单轴记录。只核对命令、回包和编码器，不推断实物履带方向。"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct

HEAD = struct.Struct('<13Ii')
FRAME = struct.Struct('<9I')
CAP = 1024
END = ('未启动', '位移达到设定值', '点动到时', 'SA 关停', '保持键释放或过渡',
       '输入异常', '反馈或门限异常', '位移反向', '线上值超界', '总线或试验中断')


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def decode(data, axis, direction):
    check(len(data) == HEAD.size+CAP*FRAME.size, '单轴日志长度错误')
    (id_, fault, count, stage, lost, breaks, disabled, still, magic, reason, rid9,
     enable, off, sign) = HEAD.unpack_from(data)
    check(magic == 0x595A4131 and axis in range(5, 9) and axis == id_ and
          sign == direction and sign in (1, -1), '日志未完成、轴号或方向不符')
    check(stage in range(7) and disabled <= 1 and still <= 1 and reason < len(END)
          and count <= 20000 and fault <= 63, '日志头无效')
    result = dict(sha256=sha256(data).hexdigest(), id=id_, sign=sign, fault=fault, stage=stage,
                  end=END[reason], lost=lost, breaks=breaks, frames=count, rid9=rid9,
                  disabled=bool(disabled), still=bool(still), motion_permitted=False,
                  physical_direction_verified=False, active_stop_verified=False)
    if fault or stage != 6:
        return result
    check(rid9 and enable and off > enable and disabled and still and reason, '缺少保护或停机记录')
    last = fc = fd = commands = 0
    samples, tail, post = [], [], []
    for i in range(max(0, count-CAP), count):
        start, tx, rx, addr, lo, hi, rlo, rhi, phase = FRAME.unpack_from(
            data, HEAD.size+(i % CAP)*FRAME.size)
        check(last <= start < tx < rx and rx-start < 1800 and phase <= 5, '时间记录异常')
        last = rx
        raw = struct.pack('<II', rlo, rhi)
        source, status = raw[0] & 15, raw[0] >> 4
        check(status in (0, 1) and 5 <= source <= 8, '状态或来源异常')
        if addr == 0x7ff:
            check(lo == 0x00cc0000 + source and hi == 0, '非查询帧或错轴回包')
            if source != id_:
                check(not status, '旁轴出现使能')
                continue
        else:
            check(addr == source == id_, '单轴记录出现其他设备的输出')
            if lo == 0xffffffff and hi == 0xfcffffff:
                check(not fc and not fd and phase == 3 and tx//1000 == enable, '使能时序不符')
                fc = tx
            elif lo == 0xffffffff and hi == 0xfdffffff:
                check(fc and phase == 5 and (fd or tx//1000 == off), '失能时序不符')
                fd = fd or tx
            else:
                check(fc and not fd and phase == 4 and
                      not (lo == 0xffffffff and hi & 0xffffff == 0xffffff), '非预期指令')
                commands += 1
        check(status == int(bool(fc and not fd)), '状态不匹配')
        pos = int.from_bytes(raw[1:3], 'big')
        if fc and not fd:
            samples.append(pos)
        if fd:
            # Include the first direct FD reply for displacement, never for the 16 quiet polls.
            post.append((rx,pos))
        if fd and addr == 0x7ff:
            check(start//1000 > off, '失能与独立刷新未分开')
            velocity = (2*(raw[3]*16+(raw[4] >> 4))/4095-1)*(30 if axis < 7 else 10)
            tail.append((rx, pos, velocity))
    check(fc and fd and len(tail) >= 16, '缺少失能后连续复查')
    check(all(0 < b[0]-a[0] <= 4000 for a,b in zip(post,post[1:])),
          '失能后回落记录不连续')
    tail = tail[-16:]
    codes = [x[1] for x in tail]
    check(all(0 < b[0]-a[0] <= 4000 for a, b in zip(tail, tail[1:])) and
          max(abs(x[2]) for x in tail) < .05 and max(codes)-min(codes) <= 1,
          '静止证据不连续或已超限')
    # Signed along requested travel. A return to the starting code can hide a large peak.
    progress = [sign*(p-samples[0]) for p in samples]
    after = [sign*(p-samples[0]) for _,p in post]
    peak = max(max(progress),max(after))
    result.update(control_frames=commands, signed_delta_codes=progress[-1],
                  peak_along_command_codes=peak, final_along_command_codes=after[-1],
                  return_from_peak_codes=peak-after[-1],
                  extra_travel_after_last_enabled_codes=max(0,max(after)-progress[-1]),
                  max_abs_excursion_after_last_enabled_codes=max(abs(v-progress[-1]) for v in after),
                  fd_to_first_disabled_reply_us=post[0][0]-fd,
                  quiet_span_codes=max(codes)-min(codes),
                  enable_to_fd_us=fd-fc, fd_to_quiet_end_us=tail[-1][0]-fd)
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("file", type=Path)
    p.add_argument("--id", type=int, required=True, choices=range(5, 9))
    p.add_argument("--direction", type=int, required=True, choices=(-1, 1))
    a = p.parse_args()
    try:
        summary = decode(a.file.read_bytes(), a.id, a.direction)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        raise SystemExit(1 if summary['fault'] or summary['stage'] != 6 else 0)
    except (ValueError, OSError) as exc:
        p.error(str(exc))
