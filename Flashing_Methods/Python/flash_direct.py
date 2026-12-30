"""H723板1的SWD直接编程，使用起始地址应用，不依赖A/B启动记录。

沿用步兵工程的构建、直接编程、校验、复位流程。单镜像限定128KiB，
仅擦写扇区0，写前完整备份。识别旧板1A/B槽后也可迁移为直连应用，
旧槽正文保持原样，复位后运行中读取任务计数确认启动。
"""
import json
from pathlib import Path
import shutil
import struct
import subprocess
import time

import swd as recovery

ENVIRONMENTS = {
    'formal': 'mc02_board1',
    'chassis-speed': 'mc02_chassis_speed',
}
BASE = recovery.FLASH_BASE
LIMIT = recovery.BOOT_SIZE
LEGACY_SLOTS = {0x08020200: ('a', 0x08020000),
                0x08080200: ('b', 0x08080000)}
LEGACY_SLOT_SIZE = 0x60000
LEGACY_HEADER_SIZE = 0x200


def validate_image(data):
    """校验独立H723应用的长度、栈与复位向量，返回原始字节，拒绝槽镜像。"""
    if not 0x204 <= len(data) <= LIMIT or len(data) % 4:
        raise ValueError('直连镜像须为4字节对齐且长度为516..131072字节，仅占扇区0')
    stack, reset = struct.unpack_from('<II', data)
    if not 0x24000000 < stack <= 0x24050000 or stack % 8:
        raise ValueError(f'直连镜像初始栈异常 0x{stack:08x}')
    if not reset & 1 or not BASE <= reset < BASE + len(data):
        raise ValueError(f'直连镜像复位入口0x{reset:08x}不在0x08000000正文范围内')
    return data


def inspect_layout(link, work, vtor):
    """识别直连或旧板1A/B布局，保存旧槽头和向量，不改变目标内存。"""
    if vtor == BASE:
        return dict(layout='direct', vtor=vtor, migration=False)
    if vtor not in LEGACY_SLOTS:
        raise ValueError(f'当前VTOR=0x{vtor:08x}，属于未知布局，未执行擦写')
    slot, address = LEGACY_SLOTS[vtor]
    header = link.dump(f'legacy-slot-{slot}-header.bin', address, LEGACY_HEADER_SIZE)
    if len(header) != LEGACY_HEADER_SIZE or header[:8] != b'IPA1B2D1':
        raise ValueError('旧槽头长度、标识或板1角色不匹配，未执行擦写')
    _, size, crc = struct.unpack_from('<III', header, 8)
    if not 0x204 <= size <= LEGACY_SLOT_SIZE - LEGACY_HEADER_SIZE or size % 4:
        raise ValueError('旧槽正文长度异常，未执行擦写')
    vector = link.dump(f'legacy-slot-{slot}-vector.bin', vtor, LEGACY_HEADER_SIZE)
    if len(vector) != LEGACY_HEADER_SIZE:
        raise ValueError('旧槽向量表读取不完整，未执行擦写')
    stack, reset = struct.unpack_from('<II', vector)
    if not 0x24000000 < stack <= 0x24050000 or stack % 8:
        raise ValueError('旧槽初始栈异常，未执行擦写')
    if not reset & 1 or not vtor <= (reset & ~1) < vtor + size:
        raise ValueError('旧槽复位入口与槽正文范围不符，未执行擦写')
    return dict(layout='legacy-ab', vtor=vtor, migration=True, slot=slot,
                slot_base=address, application_size=size, header_crc32=f'{crc:08x}')


def runtime_symbols(elf):
    """从本次ELF取得轮询计数和RTOS故障地址，运行验证只读取这两个变量。"""
    package = Path.home() / '.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm'
    executable = shutil.which('arm-none-eabi-nm') or str(package)
    output = subprocess.check_output([executable, '-S', str(elf)], text=True)
    found = {}
    for line in output.splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[3] in ('boardPollCount', 'rtosFault'):
            size = int(fields[1], 16)
            if size not in ((4,) if fields[3] == 'boardPollCount' else (1, 2, 4)):
                raise ValueError(f'运行变量大小异常 {fields[3]}')
            address = int(fields[0], 16)
            if not 0x24000000 <= address <= 0x24050000 - size or address % size:
                raise ValueError(f'运行变量地址异常 {fields[3]}')
            found[fields[3]] = address
            if fields[3] == 'rtosFault':
                found['rtosFault_bytes'] = size
    if set(found) != {'boardPollCount', 'rtosFault', 'rtosFault_bytes'}:
        raise ValueError('本次ELF缺少控制任务运行验证变量')
    return found


def build(profile, root, work):
    """只构建选定独立应用，保存不可变BIN、ELF与校验清单，不访问硬件。"""
    environment = ENVIRONMENTS[profile]
    command = ['pio', 'run', '-e', environment]
    with subprocess.Popen(command, cwd=root, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as process:
        for line in process.stdout:
            print(line, end='', flush=True)
        status = process.wait()
        if status:
            raise subprocess.CalledProcessError(status, command)
    source = root / '.pio/build' / environment
    data = validate_image((source / 'firmware.bin').read_bytes())
    image, elf = work / 'application-direct.bin', work / 'application-direct.elf'
    image.write_bytes(data)
    shutil.copyfile(source / 'firmware.elf', elf)
    symbols = runtime_symbols(elf)
    manifest = dict(layout='direct', environment=environment, base=BASE, size=len(data),
                    crc32=f'{recovery.crc32(data):08x}', symbols=symbols)
    (work / 'images.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'直连应用校验通过，入口0x08000000，{len(data)}字节，CRC32={recovery.crc32(data):08x}',
          flush=True)
    return image, symbols


def prepare_flash(link, work):
    """核对H723空闲状态及扇区0保护，仅清已置位的W1C标志，不更改选项字节。"""
    before = recovery.flash_snapshot(link, work, 'direct-prepare-before')
    if any(not isinstance(value, int) for value in before.values()):
        raise RuntimeError('Flash状态读取失败，尚未执行擦写')
    if before['SR1'] & recovery.FLASH_BUSY_MASK:
        raise RuntimeError('Flash仍忙，尚未执行擦写')
    if not before['WPSN_CUR1'] & 1:
        raise RuntimeError('扇区0有写保护，保留保护配置')
    clear = before['SR1'] & recovery.FLASH_CLEARABLE_MASK
    if clear:
        link.command(f'mww 0x{recovery.FLASH_CCR1:08x} 0x{clear:08x}')
    after = recovery.flash_snapshot(link, work, 'direct-prepare-after')
    status = after['SR1']
    if not isinstance(status, int) or status & (recovery.FLASH_BUSY_MASK | recovery.FLASH_CLEARABLE_MASK):
        raise RuntimeError('Flash状态尚未恢复空闲，见flash-direct-prepare-after.json')


def confirm_running(link, work, symbols):
    """复位后保持应用持续运行，通过VTOR、任务递增计数及故障寄存器确认启动。"""
    link.command('reset run')
    time.sleep(0.5)
    first = link.word(symbols['boardPollCount'])
    time.sleep(0.2)
    second = link.word(symbols['boardPollCount'])
    vtor = link.word(0xE000ED08)
    faults = {name: link.word(address) for name, address in {
        'CFSR': 0xE000ED28, 'HFSR': 0xE000ED2C}.items()}
    # GCC可能将RtosFault枚举编译为1字节，屏蔽相邻变量，避免把邻接RAM误判为故障。
    fault_address = symbols['rtosFault']
    faults['rtosFault'] = ((link.word(fault_address & ~3) >> (8 * (fault_address & 3)))
                          & ((1 << (8 * symbols['rtosFault_bytes'])) - 1))
    delta = (second - first) & 0xFFFFFFFF
    success = vtor == BASE and 0 < delta < 0x80000000 and not any(faults.values())
    result = dict(application_running=success, layout='direct', vtor=vtor,
                  poll_first=first, poll_second=second, poll_delta=delta, faults=faults)
    (work / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    return success


def run(args, work, image, symbols):
    """核对本车板1和来源布局、备份扇区0后直接编程，校验成功后复位验证启动。"""
    data = validate_image(image.read_bytes())
    initial = None
    halted = writing = False
    with recovery.OpenOcd(args.serial, args.speed, work, args.dap_backend) as link:
        try:
            uid = '-'.join(f'{link.word(0x1FF1E800 + 4 * i):08x}' for i in range(3))
            if uid != recovery.BOARD1_UID:
                raise ValueError(f'目标UID为{uid}，与本车底盘板1不符')
            link.command('poll')
            initial = link.command('stm32h7x.cpu0 curstate')
            if initial not in ('running', 'halted'):
                raise RuntimeError(f'目标状态{initial}尚未确认')
            link.command('halt 3000')
            halted = True
            vtor = link.word(0xE000ED08)
            before = dict(uid=uid, initial=initial, layout='unknown', vtor=vtor,
                          target_layout='direct', target_base=BASE)
            (work / 'before.json').write_text(json.dumps(before, indent=2) + '\n')
            layout = inspect_layout(link, work, vtor)
            before.update(layout)
            (work / 'before.json').write_text(json.dumps(before, indent=2) + '\n')
            if layout['migration']:
                print(f'识别到旧{layout["slot"].upper()}槽应用，'
                      '本次备份并替换扇区0引导为直连应用，A/B槽正文及板2保持原样。', flush=True)
            header = link.dump('vector-before.bin', BASE, 512)
            same = False
            if header == data[:512]:
                try:
                    link.verify(image, BASE)
                    same = True
                except RuntimeError:
                    pass
            if not same:
                backup = link.dump('sector0-before.bin', BASE, LIMIT)
                if len(backup) != LIMIT:
                    raise ValueError('扇区0备份不完整，尚未执行擦写')
                link.verify(work / 'sector0-before.bin', BASE)
                before.update(backup_file='sector0-before.bin', backup_size=len(backup),
                              backup_crc32=f'{recovery.crc32(backup):08x}')
                (work / 'before.json').write_text(json.dumps(before, indent=2) + '\n')
                prepare_flash(link, work)
                writing = True
                print('开始SWD直接编程，仅擦写扇区0，板2及其余扇区保持原样。', flush=True)
                recovery.flash_command(link, work, 'direct-write',
                    f'flash write_image erase {recovery.tcl_path(image)} 0x08000000 bin')
                link.verify(image, BASE)
            else:
                print('直连应用逐字节校验一致，跳过擦写，重新验证启动。', flush=True)
            running = confirm_running(link, work, symbols)
            halted = False
            if not running:
                raise RuntimeError('直连应用启动验证尚未通过，见result.json')
            print('板1直连应用已校验，复位后控制任务持续运行。', flush=True)
        finally:
            if halted and not writing and initial == 'running':
                link.command('resume')
            if halted and writing:
                print('直连编程或校验中止，保留停核状态、扇区0备份和日志。', flush=True)
