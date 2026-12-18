#!/usr/bin/env python3
"""离线交叉编译 C 板架空检查包。无下载、串口或探针操作。"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BASE = HERE.parent / 'dm_id'
sys.path.insert(0, str(BASE))
import dm_id

TARGET = ['-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=soft', '-std=c11',
          '-Os', '-ffreestanding', '-ffunction-sections', '-fdata-sections',
          '-Wall', '-Wextra', '-Werror', '-nostartfiles', '-Wl,--gc-sections',
          '-DSTM32F407xx', '-DDM_SCAN_BUS=1', '-DDM_JOINT', '-DDM_POSE']
INCLUDES = [BASE, HERE, ROOT / 'YZ_Chassis', ROOT / 'YZ_Chassis/motion',
            ROOT / 'Wheel_kinematics', ROOT / 'Motor_Drivers', ROOT / 'PID',
            ROOT / 'RC_Control_Computation', ROOT / 'Extern/Classic',
            dm_id.DRIVERS / 'Include', dm_id.DRIVERS / 'Device/ST/STM32F4xx/Include']


def run(*cmd):
    return subprocess.check_output(cmd, cwd=ROOT, text=True, timeout=45)


def input_image(elf):
    hal = ROOT / 'Drivers/STM32F4xx_HAL_Driver'
    core = ['dma', 'usart', 'system_stm32f4xx', 'stm32f4xx_it', 'stm32f4xx_hal_msp']
    src = [ROOT / 'Core/Src' / f'{unit}.c' for unit in core]
    src += [hal / 'Src' / f'stm32f4xx_hal{suffix}.c'
            for suffix in ('', '_cortex', '_gpio', '_rcc', '_dma', '_uart')]
    src += [HERE / 'f407_input.c', ROOT / 'RC_Control_Computation/ET08.c',
            ROOT / 'YZ_Chassis/motion/yz_keyboard.c', ROOT / 'YZ_Chassis/motion/yz_radio.c']
    flags = [arg for arg in TARGET if not arg.startswith(('-DDM_', '-mfloat-abi'))]
    incs = INCLUDES + [ROOT / 'Core/Inc', hal / 'Inc', hal / 'Inc/Legacy']
    run('arm-none-eabi-gcc', *flags, '-mfloat-abi=hard', '-mfpu=fpv4-sp-d16',
        '-DUSE_HAL_DRIVER', '-DHSE_VALUE=12000000U', '-DYZ_DAP_KEYBOARD=1',
        '-DYZ_DRIVE_BOARD=1', *[f'-I{x}' for x in incs], '-T', HERE / 'input.ld',
        *src, '-lm', '-lc', '-lgcc', '-o', elf)


def image(folder, kind, motor=0, direction=0):
    folder.mkdir()
    elf = folder / 'ram.elf'
    binary = folder / 'ram.bin'
    required = {'run'}
    forbidden = {'change', 'dm_trial_begin', 'dm_trial_tick', 'DM_EncodeMIT',
                 'HAL_FLASH_Program', 'yz_send', 'dm_stop_probe', 'dm_axis_run',
                 'dm_capture', 'dm_trial_enable_sent', 'HAL_CAN_AddTxMessage'}
    if kind == 'input':
        input_image(elf)
        required.update(['yz_io_read', 'yz_keyboard_sample', 'yz_radio_feed'])
        forbidden.update(['HAL_CAN_AddTxMessage', 'exchange', 'transmit', 'scan'])
        run('arm-none-eabi-objcopy', '-O', 'binary', elf, binary)
    elif kind == 'pose':
        dm_id.compile_image(folder, bus=1, joint=True, pose=True)
    else:
        src = [BASE / 'dm_probe.c', BASE / 'f407_ram.c']
        flags = []
        if kind == 'capture':
            required.add('dm_capture')
            flags.extend([f'-DYZ_DM_CAPTURE={motor}', f'-DYZ_DM_DIRECTION={direction}'])
            src.append(HERE / 'f407_capture.c')

        elif kind in ('stop', 'pair-stop'):
            required.update(['dm_trial_stop_sent', 'dm_trial_check_stop', 'dm_stop_probe'])
            if kind == 'pair-stop':
                flags.extend(['-DYZ_DM_STOP_PROBE=7', '-DYZ_DM_PAIR_STOP'])
            else:
                flags.append(f'-DYZ_DM_STOP_PROBE={motor}')
            src.extend([HERE / 'f407_stop.c', HERE / 'trial.c'])
        else:
            raise ValueError(kind)
        command = ['arm-none-eabi-gcc', *TARGET, *flags, *[f'-I{x}' for x in INCLUDES],
                   '-T', BASE / 'sram.ld', *src]
        libraries = ['-lm', '-lc', '-lgcc']
        if kind == 'capture' and motor:
            # 强制链接审查动力路径，不生成可下载的动力 bin。
            with tempfile.TemporaryDirectory() as scratch:
                audit = Path(scratch) / 'audit.elf'
                extra = [HERE / 'trial.c', HERE / 'f407_axis.c',
                         ROOT / 'Motor_Drivers/DM_ControlMode.c',
                         ROOT / 'YZ_Chassis/motion/yz_radio.c',
                         ROOT / 'RC_Control_Computation/ET08.c']
                run(*command, *extra, *libraries, '-Wl,-u,dm_axis_run', '-o', audit)
                needed = {'dm_axis_run', 'dm_trial_enable_sent', 'dm_trial_tick',
                          'dm_trial_stop_sent', 'dm_trial_check_stop', 'DM_EncodeMIT'}
                audit_symbols = run('arm-none-eabi-nm', '--defined-only', audit)
                if needed - {line.split()[-1] for line in audit_symbols.splitlines()}:
                    raise ValueError('单轴发送层链接不完整')
                (folder / 'link-check.txt').write_text(run('arm-none-eabi-size', audit)
                    .replace(str(audit), 'audit.elf') + audit_symbols)
        run(*command, *libraries, '-o', elf)
        run('arm-none-eabi-objcopy', '-O', 'binary', elf, binary)
    data = binary.read_bytes()
    sp, pc = struct.unpack_from('<II', data)
    symbols = run('arm-none-eabi-nm', '--defined-only', elf)
    names = {line.split()[-1].split('.')[0] for line in symbols.splitlines()}
    bad = (forbidden - required) & names
    if bad or required - names or run('arm-none-eabi-nm', '-u', elf):
        raise ValueError(f'{folder.name} 意外符号 {bad} 缺少 {required - names}')
    if (sp != 0x2001fff8 or not pc & 1 or len(data) >= 0x4000 or
            not 0x20000040 <= pc < 0x20000000 + len(data)):
        raise ValueError(f'{folder.name} SRAM 向量或长度错误')
    digest = hashlib.sha256(data).hexdigest()
    print(folder.name, len(data), digest[:16])
    return dict(name=folder.name, kind=kind, axis=motor, direction=direction,
                motion_permitted=False, size=len(data), pc=hex(pc), sha256=digest)


def build(out):
    if out.exists():
        raise FileExistsError(f'请使用新目录，保留既有构建 {out}')
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as path:
        tmp = Path(path)
        targets = [image(tmp / '00-pose', 'pose')]
        targets.append(image(tmp / '01-input', 'input'))
        for axis in range(5, 9):
            targets.append(image(tmp / f'stop-{axis}', 'stop', axis))
        targets.append(image(tmp / '02-pair', 'capture'))
        targets.append(image(tmp / 'pair-stop', 'pair-stop'))
        for axis in range(5, 9):
            for sign in (1, -1):
                name = f"observe-{axis}-" + ('plus' if sign > 0 else 'minus')
                targets.append(image(tmp / name, 'capture', axis, sign))
        if len(set(t['sha256'] for t in targets)) != len(targets):
            raise ValueError('不同目标生成了相同镜像')
        (tmp / 'README.md').write_bytes((HERE / 'README.md').read_bytes())
        (tmp / 'manifest.json').write_text(json.dumps(dict(
            compiler=run('arm-none-eabi-gcc', '--version').splitlines()[0],
            target='STM32F407 SRAM CAN1', images=targets), indent=2)+'\n')
        lines = [f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(tmp)}\n"
                 for p in sorted(tmp.rglob('*')) if p.is_file()]
        (tmp / 'SHA256SUMS').write_text(''.join(lines))
        tmp.rename(out)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    build(parser.parse_args().directory.resolve())
