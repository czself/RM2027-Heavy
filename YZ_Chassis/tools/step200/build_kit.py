#!/usr/bin/env python3
"""离线构建重装测试包。只运行编译、固定输入测试和文件复核。"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

from elftools.elf.elffile import ELFFile
from build_axes import build_all, ROOT, HERE, TRIAL
from evidence import require, static_samples, sensor_samples, watchdog_observation
from supported import supported_samples, ground_review
from decode_log import SIZE
from keyboard import verified_symbol

TARGETS = {"free": "cboard_yz_pair_free", "load": "cboard_yz_pair_load", "up": "cboard_yz_pair_up",
           "step": "cboard_yz_keyboard_full", "radio": "cboard_yz_drive"}
TESTS = ("step200_contract", "step200_tools", "keyboard_transport", "axis_contract", "field_board_io",
         "field_config_free", "field_config_load", "field_config_up", "field_config_step", "field_config_radio",
         "board_io", "standalone_io", "keyboard_io", "can1_counters", "dm_registers", "dm_batch",
         "can1_replay", "yz_chassis", "calibrate_left", "calibrate_right", "bmi088_spi", "preview_left",
         "reject_nan")
REGRESSION = ("cboard_yz_chassis", "cboard_yz_standalone", "cboard_yz_keyboard",
              "cboard_yz_imu", "cboard_yz_rtos")


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def run(log, *cmd):
    with log.open('w') as out:
        result = subprocess.run(cmd, cwd=ROOT, stdout=out, stderr=subprocess.STDOUT, timeout=480)
    if result.returncode:
        print(log.read_text()[-1800:], file=sys.stderr)
        raise RuntimeError(f"{cmd[0]} 返回 {result.returncode}，见 {log}")
    return log.read_text()


def save(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2)+'\n')


class Image:
    """Only used to compare local ELF segments to local BIN bytes."""
    def __init__(self, image):
        self.image = image

    def read_memory_block8(self, addr, size):
        offset = addr-0x08000000
        require(0 <= offset <= len(self.image)-size, "目标 BIN 不完整")
        return self.image[offset:offset+size]


def board(root, host, role, name):
    settings = json.loads(subprocess.check_output([host/f'yz_check_{role}'], timeout=8, text=True))
    require(not settings['profile_valid'] and not settings['startup_frames'] and settings['reason']==1,
            "批量归档仅支持未放行的板端配置")
    require(settings["mode"] == {"free":1, "load":2, "step":3, "radio":3, "up":4}[role], "试验档位不符")
    base = ROOT/'.pio/build'/name
    elf, binary = base/'firmware.elf', base/'firmware.bin'
    data = binary.read_bytes()
    sp, pc = struct.unpack_from('<II', data)
    require(sp == 0x20020000 and pc & 1 and 0x08000000 < pc < 0x08000000+len(data),
            "Flash 固件向量异常")
    target = Image(data)
    log_addr = verified_symbol(elf, target, "yz_step_log", SIZE)
    with elf.open('rb') as stream:
        image = ELFFile(stream)
        table = image.get_section_by_name(".symtab")
        names = {sym.name for sym in table.iter_symbols() if sym['st_shndx'] != 'SHN_UNDEF'}
        require({'yz_field_guard','yz_pair_tick','yz_link_begin','yz_link_reply',
                 'yz_record_leg','yz_record_tick','yz_motion_tick','yz_io_bind_field'} <= names,
                "板端链接缺少试验入口或保护")
        require(('yz_dap' in names)==(role!='radio'), "键鼠和 ET08 角色不匹配")
        if role!='radio':
            verified_symbol(elf,target,'yz_dap',12)
        ram_end = max(seg['p_vaddr']+seg['p_memsz'] for seg in image.iter_segments()
                      if 0x20000000 <= seg['p_vaddr'] < 0x20020000)
    require(ram_end < sp, "F407 SRAM 越界")
    folder = root/name
    folder.mkdir(parents=True)
    for f in (binary,elf):
        shutil.copyfile(f, folder/f.name)
    save(folder/'settings.json',settings)
    return dict(target=name, locked=True, motion_permitted=False, size=len(data),
                sha256=digest(binary), ram_above_segments=sp-ram_end, log_address=hex(log_addr),
                log_size=SIZE, profile=settings)


def kit(out, bench, sensors, watchdog, watchdog678=None, supported=None, ground=None):
    if out.exists():
        raise FileExistsError(f"保留已有目录，请提供新路径 {out}")
    host = ROOT/'build/step200-check'
    host.mkdir(parents=True, exist_ok=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    run(host/'configure.log', 'cmake','-S',ROOT,'-B',host,'-DCMAKE_BUILD_TYPE=Debug','-DBUILD_TESTING=ON')
    run(host/'host.log','cmake','--build',host,'-j2','--target',
        'yz_step200_test','yz_axis_test','yz_field_io_test',*[f'yz_check_{i}' for i in TARGETS],
        'yz_io_test','yz_keyboard_io_test','yz_standalone_io_test','yz_test','yz_joint_test',
        'yz_dm_test','yz_bmi_test','yz_preview','yz_calibrate')
    results = run(host/'ctest.log','ctest','--test-dir',host,'--output-on-failure','-R',
                  '^('+'|'.join(TESTS)+')$')
    require(f'0 tests failed out of {len(TESTS)}' in results, '测试目标缺失')
    print(f"PASS {len(TESTS)} offline tests",flush=True)
    envs = [*TARGETS.values(),*REGRESSION]
    arm = run(host/'arm.log','pio','run','-j','2',*[arg for e in envs for arg in ('-e',e)])
    print(f"PASS {len(envs)} STM32 builds",flush=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        d=Path(tmp)
        logs=d/'checks'
        logs.mkdir()
        (logs/'ctest.log').write_text(results.replace(str(host),'<build>'))
        (logs/'arm.log').write_text(arm[arm.rfind('Environment '):])
        run(logs/'sram.log',sys.executable,'-B',TRIAL/'build.py',d/'01-observe-sram')
        passive=json.loads((d/'01-observe-sram/manifest.json').read_text())['images']
        require(len(passive)==16 and any(e['name']=='pair-stop' for e in passive)
                and not any(e['motion_permitted'] for e in passive),
                "无动力检查镜像不符")
        axes = build_all(d/'02-axis-locked-sram')
        boards = [board(d/'03-field-locked-flash',host,key,value) for key,value in TARGETS.items()]
        require(len({b['sha256'] for b in boards})==len(TARGETS),'板端各目标应能区分')
        if bench:
            save(logs/'static.json',static_samples(bench))
        if sensors:
            save(logs/'sensors.json',sensor_samples(sensors))
        if watchdog:
            save(logs/'watchdog5.json',watchdog_observation(watchdog))
        if watchdog678:
            for axis in range(6,9):
                save(logs/f'watchdog{axis}.json',watchdog_observation(watchdog678,axis))
        if supported:
            save(logs/'supported.json',supported_samples(supported))
        if ground:
            profile = next(b['profile'] for b in boards if b['target']==TARGETS['step'])
            review = ground_review(*ground,profile)
            playback = json.loads(subprocess.check_output(
                [host/'yz_step200_test','--tracks',ground[0]/'trace.bin'],text=True,timeout=10))
            samples = review['snapshot']['axes']
            require(samples[6]['speed_outliers']==0 and
                    playback['free_trips']==playback['load_trips']==playback['up_trips']==samples[5]['speed_outliers']
                    and playback['samples']==samples[5]['samples'], "履带回放与原始速度不符")
            save(logs/'ground.json',dict(**review,track_fixture=playback))
        shutil.copyfile(HERE/'README.md',d/'README.md')
        save(d/'manifest.json',dict(hardware='F407 CAN1', motion_permitted=False,
             step_verified=False, tests=list(TESTS), board_builds=envs, passive_count=len(passive),
             axis_count=len(axes), field_profiles=boards))
        files = sorted(f for f in d.rglob('*') if f.is_file())
        checksums = {f.relative_to(d):digest(f) for f in files}
        (d/'SHA256SUMS').write_text(''.join(f"{h}  {p}\n" for p,h in checksums.items()))
        require(all(digest(d/p)==h for p,h in checksums.items()),'校验失败')
        d.rename(out)
    print(f"PASS {len(checksums)} files, {len(passive)} static + 8 locked axis + {len(TARGETS)} locked field images")
    print(out)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--bench',type=Path,help="20261217-173147-static 现场记录目录")
    parser.add_argument('--sensors',type=Path,help="20261217-174100-sensors 现场记录目录")
    parser.add_argument('--watchdog',type=Path,help="20261217-175010-watchdog5 现场记录目录")
    parser.add_argument('--watchdog678',type=Path,help="20261217-175615-watchdog678 现场记录目录")
    parser.add_argument('--supported',type=Path,help="20261217-2121-supported 架空上收与 SA 记录")
    parser.add_argument('--ground',type=Path,nargs=2,metavar=('FOLDER','REFERENCE'),
                        help="12 月 18 日 ground 目录和前一天的 ground_reference.json")
    args=parser.parse_args()
    kit(args.directory.resolve(),args.bench,args.sensors,args.watchdog,args.watchdog678,args.supported,args.ground)
