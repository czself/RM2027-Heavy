#!/usr/bin/env python3
"""板1单DAP烧录入口，可选择正式底盘或底盘速度联动专项镜像。"""
import argparse
from contextlib import contextmanager, redirect_stdout, redirect_stderr
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'Flashing_Methods/Python'))
import swd as recovery
import flash_direct as direct


class Tee:
    """将终端输出同步保存到本轮记录文件。"""

    def __init__(self, terminal, record):
        self.terminal = terminal
        self.record = record

    def write(self, text):
        self.terminal.write(text)
        self.record.write(text)
        self.flush()
        return len(text)

    def flush(self):
        self.terminal.flush()
        self.record.flush()


@contextmanager
def upgrade_lock():
    """持有工程锁，避免同一探针被并发构建或烧录。"""
    path = ROOT / '.pio/flash.lock'
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('已有构建或烧录任务正在运行') from error
        try:
            yield
        finally:
            fcntl.flock(stream, fcntl.LOCK_UN)


def parser():
    """提供步兵风格的 single、check、profile、serial 和 speed 参数。"""
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument('action', nargs='?', choices=('check', 'probe', 'update'), default='update')
    result.add_argument('--profile', choices=tuple(direct.ENVIRONMENTS), default='formal')
    result.add_argument('--serial', default='305410062834', help='接底盘板1的DAP序列号')
    result.add_argument('--speed', type=int, choices=(50, 125, 250, 500, 2000), default=2000,
                        help='SWD 时钟频率，单位 kHz，默认 %(default)s kHz')
    result.add_argument('--dap-backend', choices=('auto', 'usb_bulk', 'hid'), default='auto',
                        help='DAP通信后端，auto优先v2，hid指定v1，usb_bulk指定v2')
    return result


def probe(args, work):
    """仅建立SWD连接并读取芯片UID，跳过构建、停核、复位及Flash擦写。"""
    print(f'SWD连接诊断，探针 {args.serial}，速度 {args.speed} kHz。跳过编译与擦写。', flush=True)
    with recovery.OpenOcd(args.serial, args.speed, work, args.dap_backend) as link:
        uid = '-'.join(f'{link.word(0x1FF1E800 + 4 * index):08x}' for index in range(3))
    result = dict(uid=uid, expected_uid=recovery.BOARD1_UID,
                  board1_uid_matches=uid == recovery.BOARD1_UID,
                  adapter_serial=args.serial, speed_khz=args.speed,
                  dap_backend=args.dap_backend, flash_written=False)
    (work / 'probe.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(f'SWD已连通，实际UID {uid}，记录的底盘板1UID {recovery.BOARD1_UID}。', flush=True)
    print('芯片UID匹配底盘板1。' if result['board1_uid_matches'] else
          '芯片UID与底盘板1记录有差异，需核对实物板角色；现有UID绑定保持原样。', flush=True)
    print('诊断结束，本轮未执行擦写。', flush=True)


def execute(args):
    """选择连接诊断、离线镜像检查或板1直接编程，并保存本轮记录。"""
    with upgrade_lock():
        (ROOT / 'build').mkdir(exist_ok=True)
        work = Path(tempfile.mkdtemp(prefix='board1-flash-', dir=ROOT / 'build'))
        with (work / 'report.log').open('w', encoding='utf-8') as record, \
                redirect_stdout(Tee(sys.stdout, record)), redirect_stderr(Tee(sys.stderr, record)):
            print(f'底盘板1烧录记录 {work}', flush=True)
            print(f'方案 {args.profile}，探针 {args.serial}，操作 {args.action}，'
                  f'DAP后端 {args.dap_backend}。', flush=True)
            try:
                if args.action == 'probe':
                    probe(args, work)
                    return
                image, symbols = direct.build(args.profile, ROOT, work)
                if args.action == 'check':
                    print('离线构建与镜像校验完成，未连接实板。', flush=True)
                    return
                print('SWD接底盘板1，本工具只更新板1。', flush=True)
                direct.run(args, work, image, symbols)
            except BaseException:
                print(f'本次流程结束于错误，完整记录 {work}', file=sys.stderr, flush=True)
                raise


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        execute(args)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        print(f'烧录流程尚未完成 {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
