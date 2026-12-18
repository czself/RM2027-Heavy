"""交叉编译 8 个独立单轴工程。打包只接受未标定且锁定的配置。"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct
import sys
import tempfile
from elftools.elf.elffile import ELFFile

HERE = Path(__file__).resolve().parent
TRIAL = HERE.parent/'dm_trial'
sys.path.insert(0, str(TRIAL))
from build import BASE, INCLUDES, ROOT, TARGET, run


def check_axis(data, axis, sign):
    expected = bytearray(60)
    expected[0] = axis
    struct.pack_into('<i', expected, 40, sign)
    if data != expected:
        raise ValueError("当前批量包只能包含完全锁定的单轴配置")


def build_axis(folder, axis, sign):
    folder.mkdir()
    elf, binary = folder/'ram.elf', folder/'ram.bin'
    source = [BASE/'dm_probe.c', BASE/'f407_ram.c', HERE/'axis_entry.c',
              TRIAL/'trial.c', TRIAL/'f407_axis.c', ROOT/'Motor_Drivers/DM_ControlMode.c',
              ROOT/'YZ_Chassis/motion/yz_radio.c', ROOT/'RC_Control_Computation/ET08.c']
    run('arm-none-eabi-gcc', *TARGET, '-DYZ_SINGLE_AXIS=1', f'-DYZ_DM_CAPTURE={axis}',
        f'-DYZ_DM_DIRECTION={sign}', *[f'-I{x}' for x in INCLUDES], '-T', BASE/'sram.ld',
        *source, '-lm', '-lc', '-lgcc', '-o', elf)
    with elf.open('rb') as stream:
        image = ELFFile(stream)
        table = image.get_section_by_name('.symtab')
        names = {sym.name for sym in table.iter_symbols() if sym['st_shndx'] != 'SHN_UNDEF'}
        required = {'run', 'dm_axis_run', 'dm_capture', 'yz_axis_setup', 'dm_trial_begin',
                    'dm_trial_tick', 'dm_trial_stop_sent', 'dm_trial_check_stop', 'DM_EncodeMIT'}
        forbidden = {'change', 'dm_stop_probe', 'HAL_FLASH_Program', 'HAL_CAN_AddTxMessage'}
        if required - names or forbidden & names or run('arm-none-eabi-nm', '-u', elf):
            raise ValueError('单轴链接入口或外部符号异常')
        symbol, = table.get_symbol_by_name('yz_axis_setup')
        offset, size = symbol['st_value']-0x20000000, symbol['st_size']
        section = image.get_section(symbol['st_shndx'])
        index = symbol['st_value']-section['sh_addr']
        check_axis(section.data()[index:index+size], axis, sign)
    run('arm-none-eabi-objcopy', '-O', 'binary', elf, binary)
    data = binary.read_bytes()
    sp, pc = struct.unpack_from('<II', data)
    if sp != 0x2001fff8 or not pc & 1 or not 0x20000040 <= pc < 0x20000000+len(data) or len(data) >= 0x4000:
        raise ValueError("SRAM 向量或大小错误")
    check_axis(data[offset:offset+size], axis, sign)
    return dict(name=folder.name, axis=axis, sign=sign, locked=True, motion_permitted=False,
                size=len(data), config_offset=offset, sha256=sha256(data).hexdigest())


def build_all(out):
    if out.exists():
        raise FileExistsError(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as td:
        root = Path(td)
        entries = [build_axis(root/f"axis-{i}-{suffix}", i, sign)
                   for i in range(5, 9) for suffix, sign in (("plus", 1), ("minus", -1))]
        if len({e['sha256'] for e in entries}) != 8:
            raise ValueError("单轴目标发生重复")
        (root/'manifest.json').write_text(json.dumps(entries, indent=2)+'\n')
        root.rename(out)
    return entries


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    for entry in build_all(parser.parse_args().directory.resolve()):
        print(entry['name'], entry['size'], 'locked')
