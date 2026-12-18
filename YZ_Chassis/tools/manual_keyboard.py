"""Computer keyboard control for the dedicated cboard_yz_manual Flash image.

--check inspects local dependencies only. A device is opened only with --dap.
"""
import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import sys
from importlib.util import find_spec
from pathlib import Path
from time import monotonic

from keyboard import ARM, KEYS, probe_for, verified_symbol

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ELF = ROOT / '.pio/build/cboard_yz_manual/firmware.elf'
MAGIC = 0x594D4B31
MAILBOX_SYMBOL = 'yz_manual_mailbox'
MAILBOX_BYTES = 20
MODES = {0: '四轮驾驶', 1: '双履带手动', 2: '左后腿 7 号观测', 3: '右后腿 8 号观测'}
MODE_KEYS = {str(i + 1): i for i in MODES}
STAGES = {0: '锁定', 1: '待解锁', 2: '启动检查', 3: '已就绪',
          4: '运行', 16: '已停机', 24: '中和并失能', 25: '收尾完成',
          26: '设置临时失联保护', 27: '核对使能', 28: '确认停稳', 29: '恢复参数'}
TRACK_REASONS = ('正常', '输入关停或超时', '启动静止检查未通过', 'CAN 交换失败',
                 '电机状态异常', '速度越限', '反馈力矩越限', '温度越限',
                 '位置或力矩预算越限', '控制周期超时', '停稳未确认',
                 '失联保护参数未确认', '中和未确认', '指令后无进展', '直行时双履带行程差过大')
ACTIVE_MODES = frozenset((0, 1))
# R/F and G have no motion function in this image.
MOTION_KEYS = frozenset(('w', 's', 'a', 'd', 'q', 'e', 'space',
                         'shift_l', 'shift_r', 'control_l', 'control_r'))
# X11 fallback is used only when the input method supplies an unknown keysym.
# Recognized layout keys retain their configured meaning.
X11_KEYS = {9: 'escape', 10: '1', 11: '2', 12: '3', 13: '4',
            24: 'q', 25: 'w', 26: 'e', 27: 'r', 28: 't',
            38: 'a', 39: 's', 40: 'd', 41: 'f', 53: 'x', 65: 'space',
            50: 'shift_l', 62: 'shift_r', 37: 'control_l', 105: 'control_r'}


def encode(seq, mode=0, armed=False, keys=(), dx=0):
    if mode not in MODES:
        raise ValueError('手动档位无效')
    word = ((seq & 255) << 24) | (mode << 12)
    if armed and mode in ACTIVE_MODES:
        word |= ARM | ((max(-32, min(32, int(dx))) & 255) << 16)
        for key in keys:
            if key in MOTION_KEYS:
                word |= KEYS[key]
    return word


@dataclass(frozen=True)
class Snapshot:
    status: int
    detail: int
    position: int

    @property
    def stage(self):
        return self.status & 255

    @property
    def reason(self):
        return (self.status >> 8) & 255

    @property
    def keyboard_link(self):
        return (self.status >> 20) & 3

    @property
    def echo(self):
        return self.status >> 24

    @property
    def mode(self):
        return self.detail & 255

    @property
    def positions(self):
        return self.position & 65535, self.position >> 16


class LinkNotReady(RuntimeError):
    """The board has not yet accepted the keyboard input link."""


class EventLog:
    """One JSON object per event, including the last observed board state."""
    def __init__(self, stream=None):
        self.stream = sys.stderr if stream is None else stream

    def record(self, event, controls=None, snapshot=None, error=None, **extra):
        state = None
        if snapshot is not None:
            state = dict(status=snapshot.status, detail=snapshot.detail,
                         position=snapshot.position, mode=snapshot.mode,
                         stage=snapshot.stage, reason=snapshot.reason,
                         echo=snapshot.echo, keyboard_link=snapshot.keyboard_link,
                         positions=list(snapshot.positions))
        record = dict(time=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                      monotonic_s=monotonic(), event=event,
                      mode=controls.mode if controls is not None else None,
                      stage=snapshot.stage if snapshot is not None else None,
                      reason=snapshot.reason if snapshot is not None else None,
                      keys=sorted(controls.keys) if controls is not None else [],
                      armed=bool(controls and controls.armed),
                      seq=controls.seq if controls is not None else None,
                      boardlaststate=state)
        if error is not None:
            record['error'] = f'{type(error).__name__}: {error}'
        record.update(extra)
        try:
            self.stream.write(json.dumps(record, ensure_ascii=False) + '\n')
            self.stream.flush()
        except (OSError, ValueError):
            # Losing a log destination must not prevent the stop frame.
            pass


class Dap:
    """One aligned input write after verifying the preceding board echo."""
    def __init__(self, target, addr):
        self.target, self.addr = target, addr
        self.pending = self.pending_mode = self.pending_word = None
        self.snapshot = self.check()

    def check(self):
        magic, _, status, detail, position = self.target.read_memory_block32(self.addr, 5)
        if magic != MAGIC:
            raise RuntimeError('板上不是匹配的手动键鼠固件')
        snapshot = Snapshot(status, detail, position)
        if snapshot.mode not in MODES:
            raise RuntimeError('板端返回未知档位')
        self.snapshot = snapshot
        return snapshot

    def send(self, word):
        state = self.check()
        mode = (word >> 12) & 7
        if mode not in MODES or (mode not in ACTIVE_MODES and word & ARM):
            raise RuntimeError('该档位没有运动输出')
        if word & ARM:
            if state.keyboard_link != 3:
                raise LinkNotReady(self.details())
            if self.pending is None or state.echo != self.pending:
                raise RuntimeError('板端未确认上一帧，输入已撤销')
            if state.mode != mode or self.pending_mode != mode:
                raise RuntimeError('换档尚未确认，请保持关停')
        self.target.write32(self.addr + 4, word)
        self.target.flush()
        self.pending = word >> 24
        self.pending_mode = mode
        self.pending_word = word
        return state.status

    def details(self):
        return ('键鼠链路未就绪', '等待键鼠关停帧同步',
                '键鼠输入已关停', '键鼠链路已就绪，Esc / X 关停')[self.snapshot.keyboard_link]


class Controls:
    def __init__(self, log=None):
        self.log = log
        self.last_stop = None
        self.last_board = None
        self.fault_history = {}
        self.input_message = ''
        self.seq = self.mode = self.stage = 0
        self.stop()

    def stop(self):
        self.input_message = ''
        self.armed = False
        self.motion_release_required = False
        self.keys = set()
        self.mouse = None
        self.dx = 0
        self.filtered_dx = 0.

    def arm_attempt(self, accepted, message):
        self.input_message = message
        if self.log:
            self.log.record('arm_attempt', self, self.last_board, key='t',
                            accepted=accepted, decision=message, control_stage=self.stage)
        return accepted

    def press(self, key):
        if key in ('escape', 'pause', 'x'):
            if self.log and (self.armed or self.keys):
                self.log.record('operator_stop', self, self.last_board, key=key)
            self.stop()
            self.input_message = '已发送关停请求，等待板端状态'
            return True
        if key == 't':
            if self.mode not in ACTIVE_MODES:
                return self.arm_attempt(False, '后腿当前仅观测，不能解锁')
            if self.armed:
                if self.motion_release_required:
                    return self.arm_attempt(False, '先松开启动期间按下的动作键，再重新操作')
                return self.arm_attempt(False, '已解锁，请按住空格并操作方向键')
            if self.last_board is not None and self.last_board.mode != self.mode:
                return self.arm_attempt(False, '换档尚未确认，保持关停等待')
            if self.last_board is not None and self.last_board.keyboard_link != 3:
                return self.arm_attempt(False, '键鼠链路未就绪，保持关停等待')
            if self.stage != 1:
                state = STAGES.get(self.stage, f'状态 {self.stage}')
                return self.arm_attempt(False, f'板端当前{state}，尚未返回待解锁状态')
            if self.keys:
                return self.arm_attempt(False, '先松开动作键 ' + ' '.join(sorted(self.keys)))
            if self.mouse is not None:
                return self.arm_attempt(False, '先松开鼠标右键')
            self.armed = True
            return self.arm_attempt(True, '已请求解锁，等待板端启动检查')
        if key in MODE_KEYS:
            if self.armed or self.keys or self.mouse is not None:
                self.input_message = '请先关停并松开动作键再换档'
                return False
            self.mode = MODE_KEYS[key]
            self.stage = 0
            self.input_message = '已请求换档，等待板端确认'
            return True
        if key in ('r', 'f'):
            self.input_message = '后腿当前仅观测，R/F 没有运动功能'
            if self.log:
                self.log.record('key_rejected', self, self.last_board, key=key,
                                decision=self.input_message)
            return False
        if key in MOTION_KEYS:
            self.keys.add(key)
            return True
        return False

    def frame(self, link):
        preceding_word = getattr(link, 'pending_word', None)
        self.seq = (self.seq + 1) & 255
        actions = self.keys - {'shift_l', 'shift_r', 'control_l', 'control_r'}
        if self.armed and self.stage in (0, 1, 2) and (actions or self.mouse is not None):
            self.motion_release_required = True
        if self.motion_release_required and not actions and self.mouse is None:
            self.motion_release_required = False
            self.input_message = ''
        waiting = self.armed and (self.stage in (0, 1, 2) or self.motion_release_required)
        if self.motion_release_required:
            self.input_message = '启动检查期间收到动作键，请先松开，再重新操作'
        if (self.mouse is not None and 'space' in self.keys and
                not self.keys.intersection(('q', 'e'))):
            self.filtered_dx = .55 * self.filtered_dx + .45 * max(-32, min(32, self.dx))
        else:
            self.filtered_dx = 0.
        if waiting:
            self.filtered_dx = 0.
        try:
            status = link.send(encode(self.seq, self.mode, self.armed,
                                      () if waiting else self.keys, round(self.filtered_dx)))
        except LinkNotReady as exc:
            self.last_board = getattr(link, 'snapshot', self.last_board)
            if self.log:
                self.log.record('keyboard_link_unready', self, self.last_board, error=exc)
            self.stop()
            status = link.send(encode(self.seq, self.mode))
        except Exception as exc:
            self.last_board = getattr(link, 'snapshot', self.last_board)
            if self.log:
                self.log.record('transport_exception', self, self.last_board, error=exc)
            self.stop()
            self.seq = (self.seq + 1) & 255
            try:
                link.send(encode(self.seq, self.mode))
            except Exception:
                pass
            raise
        self.dx = 0
        self.last_board = getattr(link, 'snapshot', self.last_board)
        prior_stage = self.stage
        self.stage = status & 255
        if self.last_board is not None:
            if self.stage == 16 and self.last_board.reason:
                self.fault_history[self.last_board.mode] = self.last_board
            elif self.stage in (3, 4) and not self.last_board.reason:
                self.fault_history.pop(self.last_board.mode, None)
        off_confirmed = (preceding_word is not None and not preceding_word & ARM and
                         self.last_board is not None and
                         self.last_board.echo == preceding_word >> 24)
        if ((self.armed and self.stage in (3, 4) and not self.motion_release_required) or
                (self.stage == 1 and prior_stage != 1) or
                (self.stage == 1 and off_confirmed and
                 self.input_message == '已发送关停请求，等待板端状态')):
            self.input_message = ''
        stop_key = ((self.last_board.mode, self.stage, self.last_board.reason)
                    if self.last_board is not None and self.stage == 16 else None)
        if stop_key != self.last_stop:
            if stop_key is not None and self.log:
                self.log.record('board_stop', self, self.last_board)
            self.last_stop = stop_key
        if self.stage in (16, 25):
            self.stop()
        return status


class KeyEvents:
    """Track physical key edges separately from the requested motion keys."""
    def __init__(self, controls, log=None, window_system=None):
        self.controls, self.log = controls, log
        self.pressed = set()
        self.keycodes = {}
        self.t_release_required = False
        self.fallback = X11_KEYS if window_system == 'x11' else {}

    def normalize(self, key, keycode=0):
        if keycode and keycode in self.keycodes:
            return self.keycodes[keycode]
        key = key.lower()
        if key in MOTION_KEYS or key in MODE_KEYS or key in ('r', 'f', 't', 'escape', 'pause', 'x'):
            return key
        return self.fallback.get(keycode, key)

    def clear_physical(self):
        # Esc/focus loss cancels requests. Holding T through cancellation must
        # never turn its next auto-repeat into a fresh unlock request.
        self.t_release_required |= 't' in self.pressed
        self.pressed.clear()
        self.keycodes = {code: key for code, key in self.keycodes.items()
                         if key == 't' and self.t_release_required}

    def down(self, key, **physical):
        c = self.controls
        code = physical.get('keycode', 0)
        key = self.normalize(key, code)
        if self.log:
            self.log.record('key_received', c, c.last_board, key=key,
                            pressed=sorted(self.pressed), **physical)
        if key in ('escape', 'pause', 'x'):
            accepted = c.press(key)
            self.clear_physical()
            return accepted
        if key in self.pressed:
            if key == 't':
                return c.arm_attempt(False, 'T 仍在按下状态，请松开后重按')
            return False
        # Unknown/input-method keys must never become persistent held controls.
        if key in ('r', 'f'):
            return c.press(key)
        known = key in MOTION_KEYS or key == 't' or key in MODE_KEYS
        if not known:
            if self.log:
                self.log.record('key_rejected', c, c.last_board, key=key,
                                decision='未识别的控制键', **physical)
            return False
        self.pressed.add(key)
        if code:
            self.keycodes[code] = key
        if key == 't':
            if self.t_release_required:
                return c.arm_attempt(False, '先松开 T，再按一次解锁')
            held = self.pressed.intersection(MOTION_KEYS)
            if held:
                return c.arm_attempt(False, '先松开动作键 ' + ' '.join(sorted(held)))
        return c.press(key)

    def up(self, key, keycode=0):
        key = self.normalize(key, keycode)
        self.pressed.discard(key)
        self.controls.keys.discard(key)
        if keycode:
            self.keycodes.pop(keycode, None)
        if key == 't':
            self.t_release_required = False


def state_text(snapshot, controls):
    """Explain current board readiness separately from an old fault reason."""
    from keyboard import REASONS as wheel_reasons
    s = snapshot
    stage = STAGES.get(s.stage, f'状态 {s.stage}')
    history = controls.fault_history.get(s.mode) if s.stage == 1 and not s.reason else None
    reason = history.reason if history is not None else s.reason
    cause = (wheel_reasons[reason] if s.mode == 0 and reason < len(wheel_reasons)
             else TRACK_REASONS[reason] if s.mode == 1 and reason < len(TRACK_REASONS)
             else '履带配置读取不匹配' if reason == 31 else f'原因 {reason}')
    if s.mode >= 2:
        return stage, '软限位和承重未标定，R/F 未就绪'
    if s.stage == 16:
        message = f'板端停机  {cause}；尚未恢复至待解锁'
    elif s.stage == 1:
        message = (f'上次停机  {cause}；当前已关停，T 将重新做启动检查'
                   if reason else '当前已关停，松开动作键后按 T 解锁')
    elif s.stage in (24, 26, 27, 28, 29):
        message = f'板端正在{stage}，请等待状态更新'
    else:
        message = ''
    if controls.input_message:
        message = controls.input_message + ('  ' + message if message else '')
    return stage, message


def run(link, log=None):
    import tkinter as tk
    root = tk.Tk()
    root.title('重装 · 实车逐项手动验证')
    root.configure(bg='#101924')
    c = Controls(log)
    c.mode = link.snapshot.mode
    events = KeyEvents(c, log, root.tk.call('tk', 'windowingsystem'))
    pressed, releases = events.pressed, {}
    last = monotonic()

    def line(text='', size=13, color='#d2deec'):
        label = tk.Label(root, text=text, fg=color, bg='#101924', anchor='w',
                         font=('sans', size), padx=24, pady=6)
        label.pack(fill='x')
        return label

    line('实车 DAP · 纯键鼠手动控制', 14, '#ffad65')
    title = line('等待板端确认', 22, '#ffffff')
    info, feedback, alert = line(), line(), line(color='#ffad65')
    line('关停时选档    1 四轮    2 履带    3 左后腿观测    4 右后腿观测')
    line('T 解锁    按住空格配合方向键    Esc / X 关停', 14, '#ffffff')
    line('四轮    W/S 前后    A/D 横移    Q/E 或鼠标右键左右转向')
    line('履带    W/S 前后    A/D 或 Q/E 差速转向    鼠标右键转向')
    line('后腿    软限位和承重未标定，R/F 未就绪，仅显示位置', color='#ffad65')
    held = line(color='#80b2ed')

    def stop(event=None, reason='local_stop'):
        if log and (c.armed or c.keys):
            log.record(reason, c, getattr(link, 'snapshot', None))
        c.stop()
        events.clear_physical()

    def down(e):
        key = events.normalize(e.keysym, e.keycode)
        if key in releases:
            root.after_cancel(releases.pop(key))
        events.down(key, keysym=e.keysym, keycode=e.keycode, char=e.char)

    def up(e):
        key = events.normalize(e.keysym, e.keycode)
        def release():
            releases.pop(key, None)
            events.up(key, e.keycode)
        if key not in releases:
            # XWayland can deliver an auto-repeat press after an idle cycle.
            # Briefly coalesce motion releases; Esc and focus loss stay immediate.
            releases[key] = (root.after(8, release) if key in MOTION_KEYS
                             else root.after_idle(release))

    def motion(e):
        if c.mouse is not None:
            if c.armed and 'space' in c.keys:
                c.dx += e.x_root - c.mouse
            c.mouse = e.x_root

    def tick():
        nonlocal last
        now = monotonic()
        if now - last >= .08:
            stop(reason='desktop_stall')
        elif root.focus_displayof() is None:
            stop(reason='focus_lost')
        last = now
        try:
            c.frame(link)
            s = link.snapshot
            stage, explanation = state_text(s, c)
            title.config(text=f'{MODES[c.mode]}    {stage}')
            info.config(text=link.details())
            a, b = s.positions
            if s.mode == 1:
                text = f'左履带 5 号位置码 {a}    右履带 6 号位置码 {b}'
            elif s.mode in (2, 3):
                text = f'左后腿 7 号位置码 {a}    右后腿 8 号位置码 {b}'
            else:
                text = '四轮模式'
            feedback.config(text=text + f'    状态标志 0x{(s.detail >> 8) & 255:02X}')
            alert.config(text=explanation)
            held.config(text=('已解锁  ' if c.armed else '关停  ') + '  '.join(sorted(c.keys)))
        except Exception as exc:
            if log:
                log.record('ui_exception', c, getattr(link, 'snapshot', None), error=exc)
            stop(reason='exception_stop')
            title.config(text='输入已停止')
            alert.config(text=str(exc))
            return
        root.after(max(1, 16 - int((monotonic() - now) * 1000)), tick)

    root.bind('<KeyPress>', down)
    root.bind('<KeyRelease>', up)
    root.bind('<ButtonPress-3>', lambda e: setattr(c, 'mouse', e.x_root))
    root.bind('<B3-Motion>', motion)
    root.bind('<ButtonRelease-3>', lambda e: setattr(c, 'mouse', None))
    root.bind('<FocusOut>', lambda e: stop(reason='focus_lost'))
    root.bind('<Unmap>', lambda e: stop(reason='window_hidden'))
    root.after(0, tick)
    try:
        root.mainloop()
    finally:
        stop(reason='window_closed')
        try:
            c.frame(link)
        except Exception:
            pass


def run_dap(suffix, elf, log=None):
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    probe = probe_for(ConnectHelper.get_all_connected_probes(blocking=False), suffix)
    with Session(probe, target_override='cortex_m', connect_mode='attach', no_config=True,
                 auto_unlock=False, resume_on_disconnect=False, frequency=1000000) as session:
        target = session.target
        if (target.get_state() != Target.State.RUNNING or
                target.read32(0xe0042000) & 0xfff != 0x413):
            raise RuntimeError('目标未运行或芯片不是 F407')
        addr = verified_symbol(elf, target, MAILBOX_SYMBOL, MAILBOX_BYTES)
        link = Dap(target, addr)
        if log:
            log.record('connected', snapshot=link.snapshot)
        run(link, log)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--dap', metavar='SERIAL_SUFFIX', help='实车调试器尾号，例如 2834')
    action.add_argument('--check', action='store_true', help='只检查本地配置，不连接设备')
    parser.add_argument('--elf', type=Path, default=DEFAULT_ELF)
    parser.add_argument('--log', type=Path, help='追加 JSONL 事件日志，默认输出到 stderr')
    args = parser.parse_args(argv)
    if args.check:
        print('本地检查，未连接设备')
        print(f'固件 {args.elf}  存在 {args.elf.is_file()}')
        print('依赖 ' + '  '.join(f'{m}={find_spec(m) is not None}'
                                 for m in ('pyocd', 'elftools', 'tkinter')))
        print('纯键鼠链路，使用 T 解锁、空格保持和 Esc / X 关停')
        print('1 四轮 / 2 履带 / 3 左后腿观测 / 4 右后腿观测')
        print(f'事件日志 {args.log or "stderr"}')
        print('后腿软限位和承重未标定，R/F 未就绪')
    else:
        if not args.elf.is_file():
            parser.error(f'未找到手动键鼠固件 {args.elf}')
        if args.log:
            args.log.parent.mkdir(parents=True, exist_ok=True)
            with args.log.open('a', encoding='utf-8', buffering=1) as stream:
                run_dap(args.dap, args.elf, EventLog(stream))
        else:
            run_dap(args.dap, args.elf, EventLog())


if __name__ == '__main__':
    main()
