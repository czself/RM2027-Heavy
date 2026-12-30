"""通过模拟SWD会话验证连接诊断、直连更新与旧A/B槽迁移，不访问实板。"""
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'Flashing_Methods/Python'))
import flash
import swd
import flash_direct as direct


def check(condition, message):
    """输出统一回归记录，检查失败时终止模块。"""
    kind = 'PASS' if condition else 'FAIL'
    print(f'RMTEST\t{kind}\ttest_flash_tools.py\t0\t0\tcheck\t{message}')
    if not condition:
        raise AssertionError(message)


def test_direct_layouts():
    """模拟A/B向量、角色和长度检查，确认只有已识别布局能进入写前备份。"""
    with TemporaryDirectory() as temporary:
        work = Path(temporary)
        session = MagicMock()
        check(direct.inspect_layout(session, work, direct.BASE)['layout'] == 'direct',
              '直连应用保持现有布局识别')
        check(not session.dump.called, '直连识别跳过旧槽读取')
        for vtor, (slot, address) in direct.LEGACY_SLOTS.items():
            header = bytearray(b'\xff' * 512)
            header[:8] = b'IPA1B2D1'
            struct.pack_into('<III', header, 8, 0, 0x2000, 0x12345678)
            vector = bytearray(512)
            struct.pack_into('<II', vector, 0, 0x24050000, vtor + 0x301)
            session.reset_mock()
            session.dump.side_effect = [bytes(header), bytes(vector)]
            result = direct.inspect_layout(session, work, vtor)
            check(result['migration'] and result['slot'] == slot,
                  f'旧{slot.upper()}槽可识别为直连迁移来源')
            check([call.args[1] for call in session.dump.call_args_list] == [address, vtor],
                  f'{slot.upper()}槽读取地址与对应向量一致')
            corruptions = []
            bad = bytearray(header); bad[:8] = b'IPA1B2D2'
            corruptions.append((bytes(bad), bytes(vector)))
            bad = bytearray(header); struct.pack_into('<I', bad, 12, 0x60000)
            corruptions.append((bytes(bad), bytes(vector)))
            bad = bytearray(vector); struct.pack_into('<I', bad, 4, direct.BASE + 1)
            corruptions.append((bytes(header), bytes(bad)))
            corruptions.append((bytes(header[:20]), bytes(vector)))
            corruptions.append((bytes(header), bytes(vector[:4])))
            bad = bytearray(vector); struct.pack_into('<I', bad, 0, 0xFFFFFFFF)
            corruptions.append((bytes(header), bytes(bad)))
            for old_header, old_vector in corruptions:
                session.dump.side_effect = [old_header, old_vector]
                try:
                    direct.inspect_layout(session, work, vtor)
                except ValueError:
                    pass
                else:
                    raise AssertionError('损坏槽头或向量通过布局识别')
            check(True, f'{slot.upper()}槽错误角色、长度、栈或复位向量均在擦写前中止')
        try:
            direct.inspect_layout(session, work, 0x20000000)
        except ValueError:
            check(True, '未知向量地址保留原程序并退出')
        else:
            raise AssertionError('未知布局通过检查')


def test_direct_migration():
    """模拟完整更新顺序，验证旧A/B迁移、写前失败恢复及写后失败保留停核。"""
    cases = [('direct', direct.BASE, None), ('a', 0x08020200, None),
             ('b', 0x08080200, None), ('backup-short', 0x08020200, 'short'),
             ('backup-verify', 0x08020200, 'verify'),
             ('write-failed', 0x08020200, 'write'), ('unknown', 0x20000000, None)]
    for label, vtor, failure in cases:
        with TemporaryDirectory() as temporary:
            work = Path(temporary)
            data = bytearray(1024)
            struct.pack_into('<II', data, 0, 0x24050000, direct.BASE + 0x301)
            image = work / 'application-direct.bin'
            image.write_bytes(data)
            session = MagicMock()
            session.__enter__.return_value = session
            session.word.side_effect = [0x00230023, 0x3233510e, 0x31333635, vtor]
            session.command.side_effect = lambda command: 'running' if command.endswith('curstate') else ''
            events = []

            def dump(name, address, length):
                """生成与模拟Flash一致的备份文件并记录读取范围。"""
                events.append(('dump', name))
                result = bytearray(b'\xff' * length)
                if name.startswith('legacy-slot-') and name.endswith('-header.bin'):
                    result[:8] = b'IPA1B2D1'
                    struct.pack_into('<III', result, 8, 0, 0x2000, 0x12345678)
                elif name.startswith('legacy-slot-'):
                    struct.pack_into('<II', result, 0, 0x24050000, vtor + 0x301)
                elif name == 'sector0-before.bin' and failure == 'short':
                    result = result[:-4]
                (work / name).write_bytes(result)
                return bytes(result)

            def verify(path, address):
                """验证写前备份存在，模拟校验阶段失败以检查擦写门禁。"""
                events.append(('verify', path.name))
                if path.name == 'sector0-before.bin' and failure == 'verify':
                    raise RuntimeError('模拟备份校验失败')

            def prepare(*args):
                """记录Flash准备步骤，供核对完整备份先于擦写。"""
                events.append(('prepare', None))

            def write(link, directory, stage, command):
                """只记录写入命令，模拟写后失败时禁止恢复旧程序。"""
                events.append(('write', command))
                if failure == 'write':
                    raise RuntimeError('模拟写入失败')

            session.dump.side_effect = dump
            session.verify.side_effect = verify
            failed = False
            with patch.object(swd, 'OpenOcd', return_value=session) as opened, \
                    patch.object(direct, 'prepare_flash', side_effect=prepare), \
                    patch.object(swd, 'flash_command', side_effect=write), \
                    patch.object(direct, 'confirm_running', return_value=True) as confirm, \
                    redirect_stdout(StringIO()):
                try:
                    direct.run(SimpleNamespace(serial='305410062834', speed=50,
                                               dap_backend='hid'), work, image, {})
                except (ValueError, RuntimeError):
                    failed = True
            opened.assert_called_once_with('305410062834', 50, work, 'hid')
            writes = [event for event in events if event[0] == 'write']
            commands = [call.args[0] for call in session.command.call_args_list]
            if label == 'unknown' or failure in ('short', 'verify'):
                check(failed and not writes and not confirm.called and 'resume' in commands,
                      f'{label}在写前退出，恢复原运行状态')
            elif failure == 'write':
                check(failed and len(writes) == 1 and not confirm.called and 'resume' not in commands,
                      '擦写失败保留停核、备份与记录')
            else:
                check(not failed and len(writes) == 1 and confirm.called,
                      f'{label}布局走完编程与启动验证')
                check(events.index(('verify', 'sector0-before.bin')) <
                      events.index(('prepare', None)) < events.index(writes[0]),
                      f'{label}完整扇区备份校验成功后才进入擦写')
                check('0x08000000 bin' in writes[0][1] and
                      'flash write_image erase' in writes[0][1],
                      f'{label}仅向扇区0写入直连镜像')
                before = json.loads((work / 'before.json').read_text())
                check(before['backup_size'] == direct.LIMIT and
                      before['migration'] == (label in ('a', 'b')),
                      f'{label}记录迁移来源和完整扇区备份信息')


def main():
    """验证连接参数与UID诊断，随后覆盖布局识别、迁移顺序及失败处理。"""
    args = flash.parser().parse_args(['probe', '--speed', '50'])
    check(args.action == 'probe' and args.speed == 50, '50 kHz连接诊断命令可用')
    defaults = flash.parser().parse_args([])
    check(defaults.action == 'update' and defaults.speed == 2000 and defaults.dap_backend == 'auto',
          '默认更新使用 2000 kHz 和 auto 后端')
    check(flash.parser().parse_args(['update', '--speed', '2000']).speed == 2000,
          '可显式指定 2000 kHz')
    hid_args = flash.parser().parse_args(['probe', '--dap-backend', 'hid', '--speed', '50'])
    check(hid_args.dap_backend == 'hid', '命令行可显式选择v1/HID通道')
    check('CMD_INFO' in swd.openocd_connection_error('CMSIS-DAP command CMD_INFO failed.'),
          'DAP的USB初始化错误保留独立诊断')
    message = swd.openocd_connection_error('Error: Error connecting DP: cannot read IDR')
    check('IDR' in message and 'probe --speed 50' in message, 'IDR读取失败提示连接诊断命令')
    check(swd.openocd_connection_error('other failure') == 'OpenOCD连接失败，见openocd.log',
          '其余连接错误仍指向完整日志')
    with TemporaryDirectory() as temporary:
        session = swd.OpenOcd(defaults.serial, defaults.speed, Path(temporary))
        command = session._arguments('/usr/bin/openocd', Path(temporary), 12345)
        check('adapter speed 2000' in command, '默认 SWD 频率传入 OpenOCD')
        session = swd.OpenOcd(args.serial, args.speed, Path(temporary))
        command = session._arguments('/usr/bin/openocd', Path(temporary) / 'tool-openocd', 12345)
        check(command[command.index('-s') + 1] ==
              str(Path(temporary) / 'tool-openocd/openocd/scripts'),
              'OpenOCD参数绑定到PlatformIO脚本目录')
        check('adapter speed 50' in command, '低速参数传入OpenOCD')
        for backend in ('auto', 'usb_bulk', 'hid'):
            session = swd.OpenOcd('305410062834', 50, Path(temporary), backend)
            command = session._arguments('/usr/bin/openocd', Path(temporary), 12345)
            check(f'cmsis-dap backend {backend}' in command and
                  command.index(f'cmsis-dap backend {backend}') < command.index('init'),
                  f'{backend}后端选择在初始化前传入OpenOCD')
        try:
            swd.OpenOcd('305410062834', 50, Path(temporary), 'invalid')
        except ValueError:
            check(True, '异常DAP后端在连接前被拒绝')
        else:
            raise AssertionError('异常DAP后端通过检查')

    original_uid = swd.BOARD1_UID
    cases = (([0x00230023, 0x3233510e, 0x31333635], True),
             ([0x002e0030, 0x3135510f, 0x39363930], False))
    for words, matches in cases:
        with TemporaryDirectory() as temporary:
            work = Path(temporary)
            session = MagicMock()
            session.__enter__.return_value = session
            session.word.side_effect = words
            with patch.object(flash, 'ROOT', work), \
                    patch.object(swd, 'OpenOcd', return_value=session) as opened, \
                    patch.object(flash.direct, 'build') as build, \
                    patch.object(flash.direct, 'run') as write, \
                    redirect_stdout(StringIO()):
                flash.execute(hid_args)
            results = list((work / 'build').glob('board1-flash-*/probe.json'))
            check(len(results) == 1, '连接成功后保存一份诊断清单')
            result = json.loads(results[0].read_text(encoding='utf-8'))
            check(result['board1_uid_matches'] == matches, '实际UID匹配结果正确记录')
            check(result['flash_written'] is False, '诊断清单标明本轮未擦写')
            check(result['dap_backend'] == 'hid', '诊断清单保留HID后端选择')
            opened.assert_called_once_with(hid_args.serial, 50, results[0].parent, 'hid')
            check(not build.called and not write.called, 'probe完全跳过镜像构建与烧录入口')
            check([call.args[0] for call in session.word.call_args_list] ==
                  [0x1FF1E800, 0x1FF1E804, 0x1FF1E808], '仅读取三个UID字地址')
            check(not session.command.called, '诊断流程没有发出停核、复位或擦写命令')
            check(swd.BOARD1_UID == original_uid, '匹配或未知UID均保留原底盘板绑定')
    test_direct_layouts()
    test_direct_migration()


if __name__ == '__main__':
    main()
