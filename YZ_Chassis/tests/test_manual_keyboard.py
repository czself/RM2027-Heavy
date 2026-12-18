"""Desktop transport contracts using an in-memory mailbox, never a device."""
from pathlib import Path
import sys
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import manual_keyboard as mk


class MemoryMailbox:
    def __init__(self, keyboard_link=3, mode=0):
        self.words = [mk.MAGIC, 0, (keyboard_link << 20) | 1, mode, 0]
        self.writes = []
        self.flushes = 0

    def read_memory_block32(self, addr, count):
        if (addr, count) != (0x20001000, 5):
            raise AssertionError('incorrect mailbox read')
        return self.words[:]

    def write32(self, addr, value):
        if addr != 0x20001004:
            raise AssertionError('incorrect mailbox write')
        self.writes.append(value)

    def flush(self):
        self.flushes += 1

    def acknowledge(self):
        value = self.writes[-1]
        self.words[2] = (value & 0xff000000) | (self.words[2] & 0xffffff)
        self.words[3] = (value >> 12) & 7


class Encoding(unittest.TestCase):
    def test_layout(self):
        word = mk.encode(259, 1, True, ('space', 'w', 'a', 'q', 'r', 'g'), -999)
        self.assertEqual(word >> 24, 3)
        self.assertEqual((word >> 12) & 7, 1)
        self.assertEqual((word >> 16) & 255, 224)
        self.assertEqual(word & 4095, mk.ARM | 1024 | 1 | 4 | 64)
        self.assertFalse(word & 32768)

    def test_legs_and_shutdown_have_no_output(self):
        for mode in mk.MODES:
            self.assertEqual(mk.encode(5, mode, False, ('space', 'w'), 12), (5 << 24) | (mode << 12))
        for mode in (2, 3):
            self.assertEqual(mk.encode(9, mode, True, ('space', 'r', 'f'), 12), (9 << 24) | (mode << 12))
        with self.assertRaises(ValueError):
            mk.encode(0, 4)

    def test_snapshot(self):
        s = mk.Snapshot((255 << 24) | (3 << 20) | (12 << 8) | 16, 0xab01, 456 << 16 | 123)
        self.assertEqual((s.stage, s.reason, s.echo, s.mode, s.keyboard_link, s.positions),
                         (16, 12, 255, 1, 3, (123, 456)))


class Input(unittest.TestCase):
    def test_mode_and_neutral_unlock(self):
        c = mk.Controls()
        c.stage = 1
        c.press('w')
        c.press('t')
        self.assertFalse(c.armed)
        c.stop()
        c.press('2')
        c.stage = 1
        c.press('t')
        self.assertTrue(c.armed)
        c.press('1')
        self.assertEqual(c.mode, 1)
        c.press('escape')
        self.assertFalse(c.armed)
        c.press('3')
        c.stage = 1
        c.press('t')
        self.assertFalse(c.armed)
        self.assertEqual(c.mode, 2)
        c.press('4')
        self.assertEqual(c.mode, 3)

    def test_mouse_and_stop_clear_all_inputs(self):
        c = mk.Controls()
        c.armed = True
        c.keys = {'space', 'w'}
        c.mouse = 22
        c.dx = 30
        c.filtered_dx = 18
        c.press('x')
        self.assertEqual((c.armed, c.keys, c.mouse, c.dx, c.filtered_dx), (False, set(), None, 0, 0))


class KeyEventRecovery(unittest.TestCase):
    def setUp(self):
        self.stream = StringIO()
        self.c = mk.Controls(mk.EventLog(self.stream))
        self.c.stage = 1
        self.events = mk.KeyEvents(self.c, self.c.log)

    def log_rows(self):
        return [json.loads(s) for s in self.stream.getvalue().splitlines()]

    def test_escape_clears_stale_physical_keys(self):
        self.events.down('w')
        self.events.down('space')
        self.events.pressed.add('t')
        self.c.armed = True
        self.events.down('escape')
        self.assertEqual(self.events.pressed, set())
        self.assertEqual(self.c.keys, set())
        self.assertFalse(self.c.armed)
        self.c.stage = 1  # A later board frame confirms its neutral state.
        self.assertFalse(self.events.down('t'))
        self.events.up('t')
        self.assertTrue(self.events.down('t'))
        self.assertTrue(self.c.armed)

    def test_rejected_held_t_cannot_arm_from_autorepeat(self):
        self.events.down('w')
        self.assertFalse(self.events.down('t'))
        self.events.up('w')
        self.assertFalse(self.events.down('t'))
        self.assertFalse(self.c.armed)
        self.events.up('t')
        self.assertTrue(self.events.down('t'))

    def test_escape_cancels_held_t_until_release(self):
        self.assertTrue(self.events.down('t'))
        self.events.down('escape')
        self.assertFalse(self.events.down('t'))
        self.assertFalse(self.c.armed)
        self.events.up('t')
        self.assertTrue(self.events.down('t'))

    def test_focus_cancel_cannot_rearm_a_held_t(self):
        self.events.down('t')
        self.c.stop()
        self.events.clear_physical()
        self.assertFalse(self.events.down('t'))
        self.events.up('t')
        self.assertTrue(self.events.down('t'))

    def test_unassigned_leg_keys_never_latch(self):
        for mode in mk.MODES:
            c = mk.Controls()
            c.mode, c.stage = mode, 1
            e = mk.KeyEvents(c)
            self.assertFalse(e.down('r'))
            self.assertFalse(e.down('f'))
            self.assertEqual(e.pressed, set())
            self.assertEqual(c.keys, set())
            self.assertIn('R/F', c.input_message)
            self.assertEqual(e.down('t'), mode in mk.ACTIVE_MODES)

    def test_x11_input_method_can_resolve_physical_t(self):
        e = mk.KeyEvents(self.c, self.c.log, 'x11')
        self.assertTrue(e.down('??', keysym='??', keycode=28, char=''))
        self.assertTrue(self.c.armed)
        e.up('??', 28)
        self.assertNotIn('t', e.pressed)
        self.assertNotIn(28, e.keycodes)

    def test_release_uses_original_physical_key(self):
        e = mk.KeyEvents(self.c, window_system='x11')
        e.down('W', keycode=25)
        self.assertIn('w', self.c.keys)
        e.up('??', 25)
        self.assertNotIn('w', self.c.keys)
        self.assertEqual(e.pressed, set())

    def test_recognized_layout_wins_over_fallback(self):
        e = mk.KeyEvents(self.c, window_system='x11')
        e.down('q', keycode=38)
        self.assertEqual(self.c.keys, {'q'})
        e.up('a', 38)
        self.assertEqual(self.c.keys, set())

    def test_other_platform_does_not_use_x11_keycodes(self):
        e = mk.KeyEvents(self.c, window_system='win32')
        self.assertFalse(e.down('??', keycode=28))
        self.assertFalse(self.c.armed)

    def test_modifier_sides_release_independently(self):
        for prefix in ('shift', 'control'):
            self.events.down(prefix + '_l')
            self.events.down(prefix + '_r')
            self.events.up(prefix + '_l')
            self.assertIn(prefix + '_r', self.c.keys)
            self.events.up(prefix + '_r')
            self.assertNotIn(prefix + '_r', self.c.keys)

    def test_opposing_directions_do_not_allow_unlock(self):
        for a, b in (('w', 's'), ('a', 'd'), ('q', 'e')):
            c = mk.Controls()
            c.stage = 1
            e = mk.KeyEvents(c)
            e.down(a)
            e.down(b)
            self.assertFalse(e.down('t'))
            self.assertFalse(c.armed)

    def test_unknown_input_method_key_does_not_latch(self):
        self.assertFalse(self.events.down('??', keysym='??', keycode=28, char=''))
        self.assertEqual(self.events.pressed, set())
        self.assertTrue(self.events.down('t', keysym='t', keycode=28, char='t'))
        rows = self.log_rows()
        self.assertEqual(rows[0]['event'], 'key_received')
        self.assertEqual(rows[0]['keycode'], 28)
        self.assertEqual(rows[1]['event'], 'key_rejected')
        self.assertTrue(rows[-1]['accepted'])

    def test_t_already_armed_explains_next_action(self):
        self.c.armed = True
        self.assertFalse(self.events.down('t'))
        self.assertTrue(self.c.armed)
        row = self.log_rows()[-1]
        self.assertEqual(row['event'], 'arm_attempt')
        self.assertFalse(row['accepted'])
        self.assertIn('已解锁', row['decision'])
        self.assertIn('空格', self.c.input_message)

    def test_t_waits_for_neutral_board_stage(self):
        self.c.mode, self.c.stage = 1, 3
        self.c.last_board = mk.Snapshot((3 << 20) | 3, 1, 0)
        self.assertFalse(self.events.down('t'))
        self.assertFalse(self.c.armed)
        self.assertIn('尚未返回待解锁', self.c.input_message)
        self.assertEqual(self.log_rows()[-1]['control_stage'], 3)

    def test_t_repeats_do_not_toggle_and_release_recovers(self):
        self.assertTrue(self.events.down('t'))
        self.assertFalse(self.events.down('t'))
        self.events.up('t')
        self.c.stop()
        self.assertTrue(self.events.down('t'))

    def test_held_motion_key_rejects_t_with_diagnostic(self):
        self.events.down('space')
        self.assertFalse(self.events.down('t'))
        self.assertIn('space', self.c.input_message)
        self.assertFalse(self.c.armed)
        row = self.log_rows()[-1]
        self.assertEqual(row['event'], 'arm_attempt')
        self.assertFalse(row['accepted'])
        self.assertEqual(row['keys'], ['space'])

    def test_pending_mode_confirmation_rejects_t(self):
        self.c.mode = 1
        self.c.last_board = mk.Snapshot((3 << 20) | 1, 0, 0)
        self.assertFalse(self.events.down('t'))
        self.assertIn('换档尚未确认', self.c.input_message)

    def test_fault_state_is_not_presented_as_restartable(self):
        self.c.last_board = mk.Snapshot((3 << 20) | (3 << 8) | 16, 1, 0)
        self.c.mode, self.c.stage = 1, 16
        self.assertFalse(self.events.down('t'))
        title, text = mk.state_text(self.c.last_board, self.c)
        self.assertEqual(title, '已停机')
        self.assertIn('尚未恢复', text)
        self.assertIn('CAN 交换失败', text)

    def test_ready_state_explains_old_reason_without_blocking_recheck(self):
        self.c.last_board = mk.Snapshot((3 << 20) | (3 << 8) | 1, 1, 0)
        self.c.mode, self.c.stage = 1, 1
        title, text = mk.state_text(self.c.last_board, self.c)
        self.assertEqual(title, '待解锁')
        self.assertIn('上次停机', text)
        self.assertIn('重新做启动检查', text)
        self.assertTrue(self.events.down('t'))
        self.assertTrue(self.c.armed)


class Transport(unittest.TestCase):
    def setUp(self):
        self.memory = MemoryMailbox()
        self.link = mk.Dap(self.memory, 0x20001000)

    def begin(self, mode=0):
        self.link.send(mk.encode(1, mode))
        self.memory.acknowledge()

    def test_requires_acknowledgement(self):
        with self.assertRaises(RuntimeError):
            self.link.send(mk.encode(1, 0, True))
        self.link.send(mk.encode(1))
        with self.assertRaises(RuntimeError):
            self.link.send(mk.encode(2, 0, True))
        self.assertEqual(len(self.memory.writes), 1)
        self.memory.acknowledge()
        self.link.send(mk.encode(2, 0, True))
        self.assertTrue(self.memory.writes[-1] & mk.ARM)

    def test_arm_requires_keyboard_link_and_mode(self):
        self.begin()
        self.memory.words[2] &= ~(3 << 20)
        with self.assertRaises(mk.LinkNotReady):
            self.link.send(mk.encode(2, 0, True))
        self.memory.words[2] |= 3 << 20
        with self.assertRaises(RuntimeError):
            self.link.send(mk.encode(2, 1, True))
        self.link.send(mk.encode(2, 1))
        self.memory.acknowledge()
        self.link.send(mk.encode(3, 1, True, ('w', 'space')))
        self.assertEqual((self.memory.writes[-1] >> 12) & 7, 1)

    def test_forged_leg_arm_is_rejected(self):
        self.begin(2)
        with self.assertRaises(RuntimeError):
            self.link.send(mk.encode(2, 2) | mk.ARM)
        self.assertEqual(len(self.memory.writes), 1)

    def test_stop_write_when_echo_is_missing(self):
        self.begin()
        self.link.send(mk.encode(2, 0, True))
        c = mk.Controls()
        c.seq, c.armed = 2, True
        c.keys = {'space', 'w'}
        with self.assertRaises(RuntimeError):
            c.frame(self.link)
        self.assertFalse(c.armed)
        self.assertEqual(self.memory.writes[-1], mk.encode(4))

    def test_keyboard_link_unready_sends_shutdown(self):
        self.begin()
        self.memory.words[2] &= ~(3 << 20)
        c = mk.Controls()
        c.seq, c.armed = 1, True
        c.frame(self.link)
        self.assertFalse(c.armed)
        self.assertFalse(self.memory.writes[-1] & mk.ARM)

    def test_early_motion_keys_wait_for_release_after_startup(self):
        self.begin()
        c = mk.Controls()
        c.seq, c.stage, c.armed = 1, 1, True
        c.keys = {'space', 'w'}
        c.frame(self.link)
        self.assertTrue(self.memory.writes[-1] & mk.ARM)
        self.assertFalse(self.memory.writes[-1] & (1024 | 1))
        self.assertTrue(c.motion_release_required)
        self.memory.acknowledge()
        self.memory.words[2] = (self.memory.words[2] & ~255) | 3
        c.frame(self.link)
        self.assertFalse(self.memory.writes[-1] & (1024 | 1))
        self.assertIn('松开', c.input_message)
        self.memory.acknowledge()
        c.keys.clear()
        c.frame(self.link)
        self.assertFalse(c.motion_release_required)
        self.memory.acknowledge()
        c.keys = {'space', 'w'}
        c.frame(self.link)
        self.assertEqual(self.memory.writes[-1] & (1024 | 1), 1024 | 1)

    def test_startup_modifier_is_not_a_motion_request(self):
        self.begin()
        c = mk.Controls()
        c.seq, c.stage, c.armed = 1, 1, True
        c.keys = {'shift_l'}
        c.frame(self.link)
        self.assertTrue(self.memory.writes[-1] & mk.ARM)
        self.assertFalse(self.memory.writes[-1] & mk.KEYS['shift_l'])
        self.assertFalse(c.motion_release_required)

    def test_motor_enable_phases_keep_space_request(self):
        for stage in (26, 27):
            self.setUp()
            self.begin(1)
            c = mk.Controls()
            c.mode, c.seq, c.stage, c.armed = 1, 1, stage, True
            c.keys = {'space', 'w'}
            c.frame(self.link)
            self.assertEqual(self.memory.writes[-1] & (1024 | 1), 1024 | 1)

    def test_signature_change_prevents_writes(self):
        self.memory.words[0] = 0
        with self.assertRaises(RuntimeError):
            self.link.send(mk.encode(1))
        self.assertEqual(self.memory.writes, [])

    def test_fault_and_cleanup_withdraw_arm(self):
        for stage in (16, 25):
            self.begin()
            self.memory.words[2] = (1 << 24) | (3 << 20) | stage
            c = mk.Controls()
            c.seq, c.armed = 1, True
            c.frame(self.link)
            self.assertFalse(c.armed)

    def test_sequence_wrap(self):
        self.link.send(mk.encode(255))
        self.memory.acknowledge()
        self.link.send(mk.encode(0, 0, True))
        self.assertEqual(self.link.pending, 0)


class PendingStopDisplay(unittest.TestCase):
    def fault_then_off(self, mode=0, reason=10):
        memory = MemoryMailbox(mode=mode)
        link = mk.Dap(memory, 0x20001000)
        c = mk.Controls()
        c.mode = mode
        c.frame(link)
        memory.acknowledge()
        memory.words[2] = (memory.words[2] & ~65535) | (reason << 8) | 16
        c.frame(link)
        memory.acknowledge()
        memory.words[2] = (memory.words[2] & ~65535) | 1
        c.frame(link)
        return c, link, memory

    def test_wheel_fault_remains_visible_after_board_clears_reason(self):
        c, link, memory = self.fault_then_off()
        title, text = mk.state_text(link.snapshot, c)
        self.assertEqual(title, '待解锁')
        self.assertIn('上次停机', text)
        self.assertIn('控制器', text)
        c.press('escape')
        self.assertIn('控制器', mk.state_text(link.snapshot, c)[1])

    def test_track_fault_survives_off_and_stays_specific_to_its_mode(self):
        c, link, memory = self.fault_then_off(mode=1, reason=3)
        self.assertIn('CAN 交换失败', mk.state_text(link.snapshot, c)[1])
        wheel = mk.Snapshot((3 << 20) | 1, 0, 0)
        self.assertNotIn('CAN 交换失败', mk.state_text(wheel, c)[1])

    def test_successful_restart_clears_prior_fault(self):
        c, link, memory = self.fault_then_off()
        memory.acknowledge()
        memory.words[2] = (memory.words[2] & ~65535) | 3
        c.frame(link)
        memory.acknowledge()
        memory.words[2] = (memory.words[2] & ~65535) | 1
        c.frame(link)
        self.assertNotIn('上次停机', mk.state_text(link.snapshot, c)[1])

    def test_latest_fault_replaces_previous_fault(self):
        c, link, memory = self.fault_then_off()
        memory.acknowledge()
        memory.words[2] = (memory.words[2] & ~65535) | (17 << 8) | 16
        c.frame(link)
        memory.acknowledge()
        memory.words[2] = (memory.words[2] & ~65535) | 1
        c.frame(link)
        text = mk.state_text(link.snapshot, c)[1]
        self.assertIn('缺轮', text)
        self.assertNotIn('控制器', text)

    def test_stop_hint_clears_after_board_acknowledges_off_frame(self):
        memory = MemoryMailbox()
        link = mk.Dap(memory, 0x20001000)
        c = mk.Controls()
        c.frame(link)
        memory.acknowledge()
        c.press('escape')
        c.stage = 1
        c.frame(link)
        self.assertEqual(c.input_message, '')

    def test_fault_clears_prior_unlock_hint(self):
        memory = MemoryMailbox()
        link = mk.Dap(memory, 0x20001000)
        c = mk.Controls()
        c.frame(link)
        memory.acknowledge()
        c.stage = 1
        c.press('t')
        memory.words[2] = (memory.words[2] & ~255) | 16
        c.frame(link)
        self.assertFalse(c.armed)
        self.assertEqual(c.input_message, '')
        self.assertNotIn('已请求解锁', mk.state_text(link.snapshot, c)[1])


class EventLogging(unittest.TestCase):
    def setUp(self):
        self.stream = StringIO()
        self.log = mk.EventLog(self.stream)
        self.memory = MemoryMailbox()
        self.link = mk.Dap(self.memory, 0x20001000)
        self.link.send(mk.encode(1))
        self.memory.acknowledge()
        self.c = mk.Controls(self.log)
        self.c.seq, self.c.armed = 1, True
        self.c.keys = {'space', 'w'}

    def events(self):
        return [json.loads(line) for line in self.stream.getvalue().splitlines()]

    def test_board_stop_records_pressed_keys_and_last_state_once(self):
        self.memory.words[2] = (1 << 24) | (3 << 20) | (19 << 8) | 16
        self.c.frame(self.link)
        row, = self.events()
        self.assertEqual(row['event'], 'board_stop')
        self.assertEqual((row['mode'], row['stage'], row['reason'], row['keys']),
                         (0, 16, 19, ['space', 'w']))
        self.assertEqual(row['boardlaststate']['status'], self.memory.words[2])
        self.assertTrue(row['armed'])
        self.assertEqual(row['seq'], 2)
        self.assertFalse(self.c.armed)
        self.assertFalse(self.c.keys)
        self.c.frame(self.link)
        self.assertEqual(len(self.events()), 1)

    def test_echo_exception_records_original_keys_then_writes_stop(self):
        self.link.send(mk.encode(2, 0, True))
        self.c.seq = 2
        with self.assertRaises(RuntimeError):
            self.c.frame(self.link)
        row, = self.events()
        self.assertEqual(row['event'], 'transport_exception')
        self.assertEqual(row['keys'], ['space', 'w'])
        self.assertEqual(row['boardlaststate']['echo'], 1)
        self.assertIn('RuntimeError', row['error'])
        self.assertFalse(self.memory.writes[-1] & mk.ARM)

    def test_link_loss_has_keyboard_semantics(self):
        self.memory.words[2] &= ~(3 << 20)
        self.c.frame(self.link)
        row, = self.events()
        self.assertEqual(row['event'], 'keyboard_link_unready')
        self.assertEqual(row['boardlaststate']['keyboard_link'], 0)
        self.assertIn('键鼠链路', row['error'])
        self.assertFalse(self.memory.writes[-1] & mk.ARM)

    def test_operator_stop_uses_last_observed_board(self):
        self.c.frame(self.link)
        self.c.press('escape')
        row, = self.events()
        self.assertEqual(row['event'], 'operator_stop')
        self.assertEqual(row['key'], 'escape')
        self.assertEqual(row['keys'], ['space', 'w'])
        self.assertIsNotNone(row['boardlaststate'])

    def test_closed_log_cannot_prevent_shutdown(self):
        self.stream.close()
        self.link.send(mk.encode(2, 0, True))
        self.c.seq = 2
        with self.assertRaises(RuntimeError):
            self.c.frame(self.link)
        self.assertFalse(self.memory.writes[-1] & mk.ARM)


class CommandLine(unittest.TestCase):
    def test_check_does_not_connect(self):
        text = StringIO()
        with patch.object(mk, 'run_dap', side_effect=AssertionError('unexpected connection')):
            with redirect_stdout(text):
                mk.main(['--check'])
        self.assertIn('未连接设备', text.getvalue())
        self.assertIn('纯键鼠链路', text.getvalue())

    def test_check_does_not_create_requested_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / 'events.jsonl'
            with redirect_stdout(StringIO()):
                mk.main(['--check', '--log', str(output)])
            self.assertFalse(output.exists())

    def test_explicit_log_receives_events_without_device(self):
        with tempfile.TemporaryDirectory() as tmp:
            elf = Path(tmp) / 'image.elf'
            elf.touch()
            output = Path(tmp) / 'events.jsonl'
            def no_device(suffix, path, log):
                self.assertEqual(suffix, '2834')
                self.assertEqual(path, elf)
                log.record('offline_fixture')
            with patch.object(mk, 'run_dap', side_effect=no_device):
                mk.main(['--dap', '2834', '--elf', str(elf), '--log', str(output)])
            row, = [json.loads(s) for s in output.read_text().splitlines()]
            self.assertEqual(row['event'], 'offline_fixture')
            self.assertIsNone(row['boardlaststate'])


if __name__ == '__main__':
    unittest.main()
