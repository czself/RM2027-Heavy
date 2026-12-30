#!/usr/bin/env python3
"""H723板1 SWD直连烧录使用的OpenOCD会话与Flash记录工具。"""
import json
import re
import shutil
import socket
import subprocess
import threading
import time
import zlib
from pathlib import Path

BOARD1_UID = '00230023-3233510e-31333635'
FLASH_BASE = 0x08000000
BOOT_SIZE = 0x20000
FLASH_REGISTERS = {
    'CR1': 0x5200200C, 'SR1': 0x52002010, 'ECC_FA1': 0x52002060,
    'OPTSR_CUR': 0x5200201C, 'WPSN_CUR1': 0x52002038,
}
FLASH_CCR1 = 0x52002014
FLASH_BUSY_MASK = 0xF
FLASH_CLEARABLE_MASK = sum(1 << bit for bit in (16, 17, 18, 19, 21, 22, 23, 24, 25, 26, 27, 28))


def crc32(data):
    """计算镜像数据的无符号CRC32。"""
    return zlib.crc32(data) & 0xFFFFFFFF


def tcl_path(path):
    """将文件路径编码为单个OpenOCD Tcl参数。"""
    value = str(Path(path).resolve())
    return '"' + ''.join('\\' + c if c in '\\"$[]{}' else c for c in value) + '"'


def openocd_connection_error(output):
    """根据启动日志区分探针初始化失败和普通连接失败，不发出任何硬件命令。"""
    if 'CMSIS-DAP command CMD_INFO failed' in output:
        return ('DAP初始化失败（CMD_INFO），尚未完成SWD芯片识别，本轮未执行擦写。'
                '关闭占用该探针的调试器和串口面板，将DAP的USB端拔下后重新插入，'
                '待串口节点出现后重试。若v2持续失败，可运行 '
                './flash single probe --dap-backend hid --speed 50 检查v1/HID通道。'
                'SWD继续接板1，完整记录见openocd.log')
    if 'Error connecting DP: cannot read IDR' in output:
        return ('DAP的USB初始化已通过，SWD调试端口IDR读取失败，尚未读取芯片UID或执行擦写。'
                '核对目标板供电、共地、SWDIO与SWCLK接线；'
                '可先运行 ./flash single probe --speed 50 单独检查连接，完整记录见openocd.log')
    return 'OpenOCD连接失败，见openocd.log'

class OpenOcd:
    """通过仅绑定本机的Tcl端口维持同一SWD会话，保存实时输出与全部命令。"""

    def __init__(self, dap, speed, work, backend='auto'):
        """校验探针参数并设置日志目录，此处不连接实板。"""
        if not re.fullmatch(r'[A-Za-z0-9_-]+', dap):
            raise ValueError('探针序列号格式无效')
        if backend not in ('auto', 'usb_bulk', 'hid'):
            raise ValueError('DAP通信后端须为auto、usb_bulk或hid')
        self.dap, self.speed, self.work = dap, speed, work
        self.backend = backend
        self.process = self.connection = self.reader = None
        self.log = None

    def _arguments(self, executable, package, port):
        """构造OpenOCD命令行，明确使用PlatformIO安装的STM32H7脚本目录。"""
        commands = [f'bindto 127.0.0.1', f'tcl port {port}', 'telnet port disabled',
                    'gdb port disabled', f'cmsis-dap backend {self.backend}',
                    f'adapter serial {self.dap}', 'transport select swd']
        args = [executable, '-s', str(package / 'openocd/scripts'),
                '-f', 'interface/cmsis-dap.cfg']
        for command in commands:
            args += ['-c', command]
        args += ['-f', 'target/stm32h7x.cfg', '-c', f'adapter speed {self.speed}',
                 '-c', 'reset_config none', '-c', 'stm32h7x.cpu0 cortex_m reset_config sysresetreq',
                 '-c', 'stm32h7x.cpu0 configure -work-area-backup 1', '-c', 'init']
        return args

    def __enter__(self):
        """启动OpenOCD并等待本机Tcl连接，失败时回收子进程。"""
        package = Path.home() / '.platformio/packages/tool-openocd'
        executable = shutil.which('openocd') or str(package / 'bin/openocd')
        with socket.socket() as reservation:
            reservation.bind(('127.0.0.1', 0))
            port = reservation.getsockname()[1]
        args = self._arguments(executable, package, port)
        self.log = (self.work / 'openocd.log').open('w', encoding='utf-8')
        try:
            self.process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            text=True, bufsize=1)
            self.reader = threading.Thread(target=self._copy_output, daemon=True)
            self.reader.start()
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                if self.process.poll() is not None:
                    self.reader.join(timeout=5)
                    output = (self.work / 'openocd.log').read_text(encoding='utf-8', errors='replace')
                    raise RuntimeError(openocd_connection_error(output))
                try:
                    self.connection = socket.create_connection(('127.0.0.1', port), timeout=0.25)
                    self.connection.settimeout(1)
                    return self
                except (ConnectionError, TimeoutError):
                    time.sleep(0.1)
            raise TimeoutError('等待OpenOCD Tcl端口超时')
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def _copy_output(self):
        """持续保存并显示OpenOCD日志，长时间读取时保留进度来源。"""
        for line in self.process.stdout:
            self.log.write(line)
            self.log.flush()
            print(line, end='', flush=True)

    def command(self, command):
        """执行一条Tcl命令，以显式catch状态判断失败，任何失败均抛出异常。"""
        with (self.work / 'commands.log').open('a', encoding='utf-8') as log:
            log.write(command + '\n')
        wrapped = ('if {[catch {' + command + '} swd_result]} '
                   '{set swd_reply "ERROR $swd_result"} else {set swd_reply "OK $swd_result"}')
        self.connection.sendall(wrapped.encode() + b'\x1a')
        reply = bytearray()
        deadline = time.monotonic() + 300
        next_notice = time.monotonic() + 5
        while b'\x1a' not in reply:
            try:
                chunk = self.connection.recv(65536)
            except socket.timeout:
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError('SWD单次操作超过300秒，保留日志')
                if now >= next_notice:
                    print('SWD操作仍在进行，OpenOCD日志持续保存中。', flush=True)
                    next_notice = now + 5
                continue
            if not chunk:
                raise ConnectionError('OpenOCD Tcl连接中断')
            reply.extend(chunk)
            if len(reply) > 1024 * 1024:
                raise RuntimeError('OpenOCD Tcl返回长度异常')
        text = reply.split(b'\x1a', 1)[0].decode(errors='replace')
        if not text.startswith('OK '):
            raise RuntimeError(f'SWD命令失败 {command}\n{text}')
        return text[3:].strip()

    def word(self, address):
        """读取一个32位寄存器或Flash字，返回无符号整数。"""
        return int(self.command(f'lindex [read_memory 0x{address:08x} 32 1] 0'), 0)

    def dump(self, name, address, length):
        """按4KiB分块备份，单块读失败最多重试三次，完整后才发布备份文件。"""
        path = self.work / name
        print(f'读取 {name}，{length} 字节', flush=True)
        temporary = path.with_name(path.name + '.part')
        chunk_path = path.with_name(path.name + '.chunk')
        with temporary.open('wb') as stream:
            for offset in range(0, length, 4096):
                size = min(4096, length - offset)
                for attempt in range(3):
                    try:
                        chunk_path.unlink(missing_ok=True)
                        self.command(f'dump_image {tcl_path(chunk_path)} 0x{address + offset:08x} 0x{size:x}')
                        data = chunk_path.read_bytes()
                        if len(data) != size:
                            raise RuntimeError(f'{name}偏移0x{offset:x}读回长度不完整')
                        break
                    except RuntimeError:
                        if attempt == 2:
                            raise
                        print(f'{name}偏移0x{offset:x}读取失败，正在重试{attempt + 1}/2', flush=True)
                        time.sleep(0.05)
                stream.write(data)
        temporary.replace(path)
        chunk_path.unlink(missing_ok=True)
        return path.read_bytes()

    def verify(self, path, address):
        """通过OpenOCD核对文件与Flash，差异立即中止后续写入。"""
        self.command(f'verify_image {tcl_path(path)} 0x{address:08x} bin')

    def __exit__(self, exc_type, exc, traceback):
        """关闭通信并回收OpenOCD线程，不隐式复位或恢复目标。"""
        if self.process:
            if self.process.poll() is None:
                # 正常shutdown先结束USB事务，避免SIGTERM打断事务后产生误导性的探针错误。
                try:
                    if self.connection:
                        self.connection.sendall(b'shutdown\x1a')
                    self.process.wait(timeout=3)
                except (OSError, subprocess.TimeoutExpired):
                    self.process.terminate()
                    try:
                        self.process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        self.process.kill()
                        self.process.wait()
            if self.reader:
                self.reader.join(timeout=5)
        if self.connection:
            self.connection.close()
        if self.log:
            self.log.close()

def flash_snapshot(link, work, stage):
    """记录每次Flash操作前后的状态、写保护和ECC地址；不读取疑似损坏的A槽。"""
    values = {}
    for label, address in FLASH_REGISTERS.items():
        try:
            values[label] = link.word(address)
        except (OSError, RuntimeError, ValueError) as error:
            values[label] = str(error)
    (work / f'flash-{stage}.json').write_text(json.dumps(values, indent=2) + '\n')
    return values

def flash_command(link, work, stage, command):
    """执行限定的擦写命令，无论成功失败都保存结果状态，不自动重试擦写。"""
    start = time.monotonic()
    error = None
    try:
        link.command(command)
    except (OSError, RuntimeError, ValueError) as exception:
        error = str(exception)
        raise
    finally:
        status = flash_snapshot(link, work, stage)
        status.update(elapsed_seconds=time.monotonic() - start, command=command, error=error)
        (work / f'flash-{stage}.json').write_text(json.dumps(status, indent=2) + '\n')
        if error:
            value = status.get('SR1')
            print(f'Flash操作失败，结果SR1={value:#010x}' if isinstance(value, int)
                  else 'Flash操作失败，结果状态读取也失败', flush=True)
