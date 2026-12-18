#!/usr/bin/env python3
"""RoboMaster C 板 SRAM 达妙 ID 工具。无参数只显示用法。"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile

import dm_joint

HERE = Path(__file__).resolve().parent
DRIVERS = HERE.parents[2] / 'Drivers' / 'CMSIS'
TAIL = 14 + 9 * 31
WORDS = TAIL + 17
RESULTS = ('incomplete', 'scanned', 'changed', 'already_set', 'clock_failed',
           'can_failed', 'bad_request', 'ambiguous', 'check_failed', 'write_unverified',
           'temporary', 'store_unconfirmed', 'verify_failed')
FIELDS = ('bus', 'id', 'master', 'version', 'mode', 'pmax', 'vmax', 'tmax', 'valid')


def decode(blob):
    a = struct.unpack(f'<{WORDS}I', blob)
    if a[0] != 0x59445a31 or not 0 < a[1] < len(RESULTS) or a[2] > 30:
        raise RuntimeError(f'扫描未完成或返回结构异常，头部 {a[:6]}')

    def motor(idx):
        start = 14 + 9*idx
        d = dict(zip(FIELDS, a[start:start+9]))
        for key in ('pmax', 'vmax', 'tmax'):
            val = struct.unpack('<f', struct.pack('<I', d[key]))[0]
            d[key] = val if (d['valid'] & 2 and math.isfinite(val) and val > 0) else None
        return d

    return {'status': RESULTS[a[1]], 'errors': a[3], 'write_ack': bool(a[4]),
            'board_v_estimate': round(a[-1] * 3.3 / 4095 * (222 / 22), 2) if a[-1] <= 4095 else None,
            'store_ack': bool(a[5]), 'buses': [
                {'bus': i+1, 'tx_ok': a[6+i], 'rx': a[8+i],
                 'tx_fail': a[10+i], 'esr': hex(a[12+i]),
                 'loopback': bool(a[TAIL+i]), 'passive_frames': a[TAIL+2+i],
                 'first_id': hex(a[TAIL+4+i]) if a[TAIL+2+i] else None,
                 'last_id': hex(a[TAIL+6+i]) if a[TAIL+2+i] else None,
                 'rx_transitions': a[TAIL+8+i],
                 'tx_low': a[TAIL+10+i], 'rx_low': a[TAIL+12+i], 'samples': a[TAIL+14+i]} for i in range(2)],
            'before': [motor(i) for i in range(a[2])],
            'after': motor(30) if a[14 + 30*9] else None}


def compile_image(tmp, params=None, bus=None, *, joint=False, pose=False):
    if pose and not joint:
        raise ValueError('姿态采集只可配合 CAN1 只读联检')
    if joint and (params is not None or bus != 1):
        raise ValueError('联检只允许 CAN1 读请求')
    elf, binary = tmp / 'ram.elf', tmp / 'ram.bin'
    cmd = ['arm-none-eabi-gcc', '-mcpu=cortex-m4', '-mthumb', '-Os', '-std=c11',
           '-fno-builtin', '-ffreestanding', '-Wall', '-Wextra', '-Werror', '-nostdlib',
           '-I', str(DRIVERS / 'Include'), '-I', str(DRIVERS / 'Device/ST/STM32F4xx/Include'),
           '-T', 'sram.ld', 'dm_probe.c', 'f407_ram.c', '-o', str(elf)]
    if bus:
        cmd.append(f"-DDM_SCAN_BUS={bus}u")
    if joint:
        cmd.append('-DDM_JOINT=1')
    if pose:
        cmd.append('-DDM_POSE=1')
    if params:
        cmd += ['-DDM_ALLOW_ID=1'] + [f'-DDM_{k}={v}u' for k, v in params.items()]
    subprocess.run(cmd, check=True, cwd=HERE, timeout=30)
    subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', elf, binary],
                   timeout=10, check=True)
    image = binary.read_bytes()
    sp, pc = struct.unpack_from('<II', image)
    if len(image) >= 0x4000 or sp != 0x2001fff8 or not pc & 1 or not (
            0x20000040 <= pc < 0x20000000 + len(image)):
        raise RuntimeError('非法 SRAM 映像')
    return binary, sp, pc


def decode_joint(blob):
    if len(blob) != 4 * (WORDS + dm_joint.WORDS):
        raise ValueError('联检报告长度异常')
    result = decode(blob[:4*WORDS])
    result.update(dm_joint.decode(blob[4*WORDS:]))
    return result


def run(tmp, serial, params, bus, *, joint=False, pose=False):
    binary, sp, pc = compile_image(tmp, params, bus, joint=joint, pose=pose)
    words = WORDS + (dm_joint.WORDS if joint else 0)
    if pose:
        import dm_pose
        words += dm_pose.WORDS
    if not re.fullmatch('[A-Za-z0-9_-]{1,80}', serial):
        raise ValueError('调试器序列号无效')
    # 禁用监听端口。固件仅从二进制写入 SRAM。reset halt 后无 reset run。
    cfg = f"""source [find interface/cmsis-dap.cfg]
adapter serial {serial}
transport select swd
adapter speed 500
gdb_port disabled
tcl_port disabled
telnet_port disabled
swd newdap f4 cpu -expected-id 0x2ba01477
dap create f4.dap -chain-position f4.cpu
target create f4.cpu cortex_m -dap f4.dap
f4.cpu configure -work-area-phys 0x20010000 -work-area-size 4096 -work-area-backup 0
cortex_m reset_config sysresetreq
init
if {{([lindex [read_memory 0xe0042000 32 1] 0] & 0xfff) != 0x413 ||
     [lindex [read_memory 0x1fff7a22 16 1] 0] != 1024}} {{ error "wrong device" }}
set old [read_memory 0x08000000 32 2]
reset halt
wait_halt 1000
load_image ram.bin 0x20000000 bin
verify_image ram.bin 0x20000000 bin
mww 0x20004000 0
reg msp {hex(sp)}
reg sp {hex(sp)}
reg xpsr 0x01000000
resume {hex(pc & ~1)}
for {{set i 0}} {{$i < 400}} {{incr i}} {{
    sleep 25
    if {{[lindex [read_memory 0x20004000 32 1] 0] == 0x59445a31}} {{break}}
}}
dump_image report.bin 0x20004000 {words*4}
if {{$old ne [read_memory 0x08000000 32 2]}} {{ error "vector changed" }}
echo "SRAM_DONE"
shutdown
"""
    (tmp / 'ram.cfg').write_text(cfg)
    p = subprocess.run(['openocd', '-f', 'ram.cfg'], cwd=tmp, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, text=True, timeout=25)
    if p.returncode or 'SRAM_DONE' not in p.stdout or 'Error:' in p.stdout:
        raise RuntimeError(p.stdout)
    blob = (tmp / 'report.bin').read_bytes()
    if pose:
        out = decode_joint(blob[:-4*dm_pose.WORDS])
        out.update(dm_pose.decode(blob[-4*dm_pose.WORDS:]))
    else:
        out = decode_joint(blob) if joint else decode(blob)
    out.update(scan_bus=bus, probe_suffix=serial[-4:], timestamp=datetime.now(timezone.utc).isoformat(),
               ram_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(), request=params)
    return out


def inventory(scan, bus, count):
    if (bus not in (1, 2) or count not in range(1, 16) or
            scan['status'] != 'scanned' or len(scan['before']) != count or scan['errors'] or
            scan['buses'][bus-1]['tx_fail'] or not scan['buses'][bus-1]['tx_ok']):
        raise ValueError('接线台数与不同地址总数不符，或总线通信失败')
    devices = {d['id']: d for d in scan['before']}
    if len(devices) != count or any(
        d['bus'] != bus or not (d['valid'] & 1) or d['id'] not in range(1, 16) or
        d['master'] not in range(0x7ff) or d['mode'] not in range(1, 5)
        for d in devices.values()
    ):
        raise ValueError('地址重复或寄存器回读异常')
    return devices


def prepare_change(devices, old, new):
    if (old not in devices or new not in range(1, 16) or (new in devices and old != new) or
            any(new == motor['master'] for motor in devices.values())):
        raise ValueError('旧号不存在或目标地址有冲突')
    d = devices[old]
    return {'BUS': d['bus'], 'OLD': old, 'NEW': new, 'MST': d['master'],
            'VER': d['version'], 'MODE_EXPECTED': d['mode'],
            'MASK': sum(1 << idx for idx in devices)}


def mapping(pairs):
    if not pairs or any(not re.fullmatch(r'(?:[1-9]|1[0-5])=(?:[1-9]|1[0-5])', pair)
                        for pair in pairs):
        raise ValueError('目标格式为 旧号=新号，范围 1 至 15')
    values = [tuple(map(int, pair.split('='))) for pair in pairs]
    if len(dict(values)) != len(values) or len({b for _, b in values}) != len(values):
        raise ValueError('旧号或新号有重复')
    return values


def sequence(scan, bus, count, pairs, execute):
    devices = inventory(scan, bus, count)
    if (len(pairs) != count or set(devices) != {a for a, _ in pairs} or
            len({b for _, b in pairs}) != count):
        raise ValueError('必须列明每一台的旧号，保留原号可填同一数字')
    # 先检查整个批次。禁止借用现有号做中转，也不做循环交换。
    for a, b in pairs:
        prepare_change(devices, a, b)
    results = []
    for a, b in pairs:
        if a == b:
            results.append({'status': 'already_set', 'id': a})
            continue
        req = prepare_change(devices, a, b)
        out = execute(req)
        results.append(out)
        if out['status'] != 'changed':
            if out['status'] == 'already_set':
                results[-1] = dict(out, board_status=out['status'], status='verify_failed')
            return results
        # 最后一台也必须通过保存确认和回读，不能仅依据进度码返回成功。
        after = out['after']
        if (not out['store_ack'] or not after or not (after['valid'] & 1) or
                after['id'] != b or out['errors'] or out['buses'][bus-1]['tx_fail'] or
                any(after[k] != devices[a][k] for k in ('bus', 'master', 'version', 'mode'))):
            results[-1] = dict(out, board_status=out['status'], status='verify_failed')
            return results
        devices.pop(a)
        devices[b] = after
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('action', choices=['build', 'scan', 'check', 'pose', 'set', 'batch'])
    parser.add_argument('--from-json', type=Path, help='check 或 pose 复核既有采集记录，不使用调试器')
    parser.add_argument('--field-legs', action='store_true', help='pose 对比本车落地与自然下垂参考')
    parser.add_argument('--serial', help='CMSIS-DAP 序列号')
    parser.add_argument('--pause-board', action='store_true', help='原程序会暂停，C 板复位后恢复')
    parser.add_argument('--single-dm', action='store_true', help='已确认只有一台达妙通电且失能')
    parser.add_argument('--bus', type=int, choices=(1, 2))
    parser.add_argument('--old', type=int, choices=range(1, 16))
    parser.add_argument('--new', type=int, choices=range(1, 16))
    parser.add_argument('--count', type=int, choices=range(2, 16), help='实际通电达妙台数')
    parser.add_argument('--map', nargs='+', help='每台填 旧ID=新ID')
    parser.add_argument('--all-disabled', action='store_true', help='已确认总线上的达妙全部失能')
    args = parser.parse_args(argv)
    if args.from_json is not None and args.action not in ('check', 'pose'):
        parser.error('--from-json 只可用于 check 或 pose')
    if args.field_legs and args.action != 'pose':
        parser.error('--field-legs 只可用于 pose')
    if args.action == 'pose':
        if any((args.old, args.new, args.single_dm, args.count, args.map)):
            parser.error('pose 不接受改号参数')
        import dm_pose
        if args.from_json is not None:
            if args.serial is not None or args.pause_board or args.bus is not None or args.all_disabled:
                parser.error('复查采集文件时不接受硬件参数')
            data = json.loads(args.from_json.read_text(encoding='utf-8'))
            if not isinstance(data, dict) or not isinstance(data.get('pose'), list):
                raise ValueError('缺少姿态采样')
            data.pop('leg_observation', None)
            data.pop('wheel_speed_flags', None)
        else:
            if not args.serial or not args.pause_board or args.bus != 1 or not args.all_disabled:
                parser.error('现场 pose 需要 --serial --pause-board --bus 1 --all-disabled')
            if (args.field_legs and hashlib.sha256(args.serial.encode()).hexdigest() !=
                    'a80431a8cdd99b6bdfa8f8fdde7af629ae4fbdfb6482b1d60a981824051c719e'):
                parser.error('这组参考只适用于本车 2834')
            with tempfile.TemporaryDirectory() as path:
                data = run(Path(path), args.serial, None, 1, joint=True, pose=True)
        if args.field_legs and data.get('probe_suffix') != '2834':
            raise ValueError('无法匹配本车采样来源')
        data['assessment'] = dm_joint.assess(data)
        try:
            data['summary'] = dm_pose.summarize(data['pose'])
            if args.field_legs:
                data['wheel_speed_flags'] = [
                    w['esc'] for w in data['wheels']['ids']
                    if w['peak_abs_rpm'] >= dm_pose.FIELD_ROTOR_RPM]
            data['capture_ok'] = (data['assessment']['passed'] and
                                  not data.get('wheel_speed_flags') and
                                  all(d['stable'] for d in data['summary']) and
                                  len(data['timeout_raw']) == 4 and None not in data['timeout_raw'] and
                                  len(data['refresh_group_us']) == dm_pose.ROUNDS and all(data['refresh_group_us']))
            # 整组筛选仍决定退出码。履带抖动不抹去独立有效的静态后腿读数。
            if (args.field_legs and data['assessment']['passed'] and
                    all(d['stable'] for d in data['summary'][2:])):
                data['leg_observation'] = dm_pose.leg_observation(data['pose'])
        except (KeyError, TypeError, IndexError, AttributeError) as exc:
            raise ValueError('姿态文件格式不完整') from exc
        print(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False))
        return 0 if data['capture_ok'] else 2
    if args.action == 'check':
        if any((args.old, args.new, args.single_dm, args.count, args.map, args.all_disabled)):
            parser.error('check 不接受改号参数')
        if args.from_json is not None:
            if args.serial is not None or args.pause_board or args.bus is not None:
                parser.error('离线复核不接受硬件参数')
            data = json.loads(args.from_json.read_text(encoding='utf-8'))
        else:
            if not args.serial or not args.pause_board or args.bus != 1:
                parser.error('check 需要 --from-json，或 --serial --pause-board --bus 1')
            with tempfile.TemporaryDirectory() as path:
                data = run(Path(path), args.serial, None, 1, joint=True)
        verdict = dm_joint.assess(data)
        data['assessment'] = verdict
        print(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False))
        return 0 if verdict['passed'] else 2
    if args.action == 'build':
        with tempfile.TemporaryDirectory() as path:
            f, _, _ = compile_image(Path(path))
            print(f'SRAM scan build OK ({f.stat().st_size} bytes)')
            f, _, _ = compile_image(Path(path), bus=1, joint=True)
            print(f'SRAM CAN1 check build OK ({f.stat().st_size} bytes)')
            f, _, _ = compile_image(Path(path), bus=1, joint=True, pose=True)
            print(f'SRAM CAN1 pose build OK ({f.stat().st_size} bytes)')
        return 0
    if not args.serial or not args.pause_board:
        parser.error('需要 --serial 和 --pause-board，C 板原程序将被暂停')
    if args.action == 'set' and not (args.single_dm and args.bus and args.old and args.new):
        parser.error('set 需指定 --bus --old --new --single-dm')
    if args.action == 'batch' and not (args.bus and args.count and args.all_disabled and args.map):
        parser.error('batch 需指定 --bus --count --all-disabled --map')
    count = args.count if args.action == 'batch' else 1
    pairs = mapping(args.map) if args.action == 'batch' else [(args.old, args.new)]
    if len(pairs) != count:
        parser.error('映射数量与 --count 不符')
    with tempfile.TemporaryDirectory() as path:
        scan = run(Path(path), args.serial, None, args.bus)
        if args.action == 'scan':
            print(json.dumps(scan, indent=2, ensure_ascii=False))
            return 0 if scan['status'] == 'scanned' and scan['before'] else 2

        def execute(req):
            response = run(Path(path), args.serial, req, args.bus)
            print(f"CAN{args.bus} {req['OLD']} -> {req['NEW']} {response['status']}",
                  file=sys.stderr, flush=True)
            return response

        history = sequence(scan, args.bus, count, pairs, execute)
        print(json.dumps({'initial': scan, 'actions': history}, indent=2, ensure_ascii=False))
        return 0 if (len(history) == count and
                     all(h['status'] in ('changed', 'already_set') for h in history)) else 2


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f'操作未确认成功，请先只读复查。{exc}', file=sys.stderr)
        sys.exit(2)
