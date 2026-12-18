"""按已验证的板端 ELF 导出一次已经结束的试验。无写内存、复位、暂停或烧录命令。"""
import argparse
from pathlib import Path

from decode_log import decode, HEADER, MAGIC, SIZE
from keyboard import probe_for, verified_symbol


def extract(target, elf):
    addr = verified_symbol(elf, target, "yz_step_log", SIZE)
    before = bytes(target.read_memory_block8(addr, HEADER.size))
    head = HEADER.unpack(before)
    if head[0] != MAGIC or head[5] not in (2, 3):
        raise RuntimeError("试验没有结束或记录无效，拒绝读取活动缓冲区")
    data = bytes(target.read_memory_block8(addr, SIZE))
    if before != data[:HEADER.size] or before != bytes(target.read_memory_block8(addr, HEADER.size)):
        raise RuntimeError("试验记录在读取期间发生变化")
    decode(data)
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--dap", required=True, help="唯一调试器序列号尾号")
    p.add_argument("--elf", required=True, type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if args.output.exists() or not args.elf.is_file():
        p.error("输出文件已存在或缺少对应 ELF")
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    probe = probe_for(ConnectHelper.get_all_connected_probes(blocking=False), args.dap)
    with Session(probe, target_override="cortex_m", connect_mode="attach", no_config=True,
                 auto_unlock=False, resume_on_disconnect=False, frequency=1000000) as session:
        t = session.target
        if t.get_state() != Target.State.RUNNING or t.read32(0xe0042000) & 0xfff != 0x413:
            p.error("目标未运行或芯片不匹配")
        data = extract(t, args.elf)
    with args.output.open("xb") as stream:
        stream.write(data)
    print(args.output, len(data), "bytes")


if __name__ == '__main__':
    main()
