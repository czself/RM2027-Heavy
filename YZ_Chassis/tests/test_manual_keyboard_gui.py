"""Real Tk/X11 keyboard input checks on a private Xvfb display.

The backend records encoded desktop words only. No board, CAN, motor, pyOCD,
or hardware access is involved. The test allocates its own virtual display.
"""
import argparse
from importlib.abc import MetaPathFinder
import json
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys
import tempfile
from time import monotonic
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


def isolated_child(output):
    """Allocate an X server without reading or controlling the user's display."""
    xvfb = shutil.which('Xvfb')
    if not xvfb:
        raise RuntimeError('Xvfb is required for the private offline display')
    read_fd, write_fd = os.pipe()
    env = os.environ.copy()
    env.pop('DISPLAY', None)
    env.pop('WAYLAND_DISPLAY', None)
    with tempfile.TemporaryFile() as errors:
        server = subprocess.Popen([xvfb, '-displayfd', str(write_fd), '-screen', '0',
                                   '1200x800x24', '-nolisten', 'tcp'],
                                  pass_fds=(write_fd,), env=env,
                                  stdout=subprocess.DEVNULL, stderr=errors)
        os.close(write_fd)
        try:
            if not select.select([read_fd], [], [], 2)[0]:
                raise RuntimeError('Private Xvfb did not report a display')
            display = os.read(read_fd, 32).decode().strip()
            if not display.isdigit():
                raise RuntimeError('Invalid private display descriptor')
            env['DISPLAY'] = ':' + display
            env['YZ_MANUAL_GUI_OFFLINE_CHILD'] = '1'
            env['PYTHONDONTWRITEBYTECODE'] = '1'
            cmd = [sys.executable, '-B', str(Path(__file__).resolve()), '--private-child']
            if output:
                cmd += ['--output', str(output)]
            return subprocess.run(cmd, env=env, timeout=7, check=False).returncode
        finally:
            os.close(read_fd)
            server.terminate()
            try:
                server.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait(timeout=.5)


class NoHardwareImports(MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'pyocd' or fullname.startswith('pyocd.'):
            raise AssertionError('Hardware package import attempted by offline GUI test')
        return None


def exercise(output):
    if os.environ.get('YZ_MANUAL_GUI_OFFLINE_CHILD') != '1':
        raise RuntimeError('GUI test must run in its private Xvfb child')
    sys.meta_path.insert(0, NoHardwareImports())
    sys.path.insert(0, str(ROOT / 'tools'))
    import manual_keyboard as ui
    import tkinter as tk

    class OfflineInputBackend:
        """Immediate dummy feedback, never evidence of board or motor behavior."""
        def __init__(self):
            self.snapshot = ui.Snapshot((3 << 20) | 1, 0, 0)
            self.pending_word = None
            self.words = []
            self.timestamps = []

        def send(self, word):
            self.words.append(word)
            self.timestamps.append(monotonic())
            self.pending_word = word
            mode = word >> 12 & 7
            stage = (4 if word & 1024 else 3) if word & ui.ARM else 1
            self.snapshot = ui.Snapshot((word & 0xff000000) | (3 << 20) | stage,
                                        mode, (20000 << 16) | 10000)
            return self.snapshot.status

        def details(self):
            return '键鼠离线输入验证 · 无设备 backend · 不代表实板或电机通过'

    backend = OfflineInputBackend()
    failures, checks, marks = [], [], {}
    event_times = {}
    root_holder, focus_holder, controls_holder = [], [], []
    start = monotonic()
    actual_tk = tk.Tk
    actual_controls = ui.Controls

    def controls_factory(*args, **kwargs):
        controls = actual_controls(*args, **kwargs)
        controls_holder.append(controls)
        return controls

    def check(name, condition):
        checks.append(name)
        if not condition:
            raise AssertionError(name)

    def root_factory():
        root = actual_tk()
        root_holder.append(root)
        def callback_error(kind, error, traceback):
            failures.append(f'{kind.__name__}: {error}')
            root.destroy()
        root.report_callback_exception = callback_error
        actual_title = root.title
        root.title = lambda text=None: (actual_title() if text is None else
                                        actual_title('键鼠离线验证 · ' + text))
        root.geometry('+30+30')

        def latest():
            return backend.words[-1] if backend.words else 0

        def down(key):
            root.event_generate('<KeyPress>', keysym=key)

        def up(key):
            root.event_generate('<KeyRelease>', keysym=key)

        def tap(key):
            down(key)
            up(key)

        def auto_repeat():
            # X11 auto-repeat queues release/press together before idle handling.
            for _ in range(5):
                up('w')
                down('w')

        def separated_repeat():
            # XWayland may deliver the repeat press after an idle cycle.
            up('w')
            root.after_idle(lambda: check('repeat release across idle retains requested W',
                                           'w' in controls_holder[-1].keys))
            root.after(2, lambda: down('w'))

        def lose_focus():
            other = tk.Toplevel(root)
            other.title('键鼠离线验证 · 独立失焦目标')
            other.geometry('200x100+900+30')
            other.update_idletasks()
            focus_holder.append(other)
            other.focus_force()

        def regain_focus():
            root.focus_force()
            if focus_holder:
                focus_holder.pop().destroy()

        def later(ms, name, function):
            def call():
                try:
                    event_times[name] = monotonic()
                    function()
                except Exception as exc:
                    failures.append(f'{name}: {type(exc).__name__}: {exc}')
                    root.destroy()
            root.after(ms, call)

        later(100, 'focus', root.focus_force)
        later(145, 'offline title', lambda: check('window title is explicitly offline',
                                                  '键鼠离线验证' in root.title()))
        later(160, 'initial ready', lambda: check('initial frames stay unarmed',
                                                bool(backend.words) and not latest() & ui.ARM))
        later(180, 'unlock', lambda: tap('t'))
        later(225, 'unlock accepted', lambda: check('T unlock encoded', bool(latest() & ui.ARM)))
        later(240, 'forward down', lambda: (down('space'), down('w')))
        later(285, 'forward encoded', lambda: check('Space+W encoded',
                                                  latest() & (ui.ARM | 1024 | 1) == ui.ARM | 1024 | 1))
        later(290, 'mark repeat', lambda: marks.update(repeat=len(backend.words)))
        for at in (300, 315, 330):
            later(at, 'auto repeat', auto_repeat)
        later(345, 'repeat across idle', separated_repeat)
        later(370, 'repeat continuity', lambda: check('auto-repeat retains W in every transmitted frame',
                                                     bool(backend.words[marks['repeat']:]) and
                                                     all(w & 1 for w in backend.words[marks['repeat']:])))
        later(385, 'reverse down', lambda: down('s'))
        later(430, 'opposite keys', lambda: check('W+S both encoded and cancel signed forward input',
                                                latest() & 3 == 3 and
                                                bool(latest() & 1) - bool(latest() & 2) == 0))
        later(440, 'release W', lambda: up('w'))
        later(485, 'reverse remains', lambda: check('release W retains held S', latest() & 3 == 2))
        later(500, 'release movement', lambda: (up('s'), up('space')))
        later(545, 'release encoded', lambda: check('release Space and direction clears motion bits',
                                                   latest() & (1024 | 15) == 0))
        later(560, 'held input before Esc', lambda: (down('space'), down('w')))
        later(580, 'Escape', lambda: tap('Escape'))
        later(625, 'Escape off', lambda: check('Esc sends unarmed word without stale held keys',
                                              latest() & (ui.ARM | 2047) == 0))
        later(640, 'release old physical keys', lambda: (up('space'), up('w')))
        later(655, 'T after Escape', lambda: tap('t'))
        later(700, 'Escape T recovery', lambda: check('T works after Escape and old key releases',
                                                     bool(latest() & ui.ARM)))
        later(710, 'Space mouse', lambda: down('space'))
        later(725, 'right button', lambda: root.event_generate('<ButtonPress-3>', x=100, y=100, rootx=130, rooty=130))
        later(745, 'right drag', lambda: root.event_generate('<B3-Motion>', x=145, y=100, rootx=175, rooty=130))
        later(780, 'mouse encoded', lambda: check('right drag encodes nonzero signed mouse delta',
                                                 bool(latest() >> 16 & 255)))
        later(790, 'right release', lambda: root.event_generate('<ButtonRelease-3>', x=145, y=100, rootx=175, rooty=130))
        later(835, 'mouse cleared', lambda: check('right release clears mouse delta',
                                                 latest() >> 16 & 255 == 0))
        later(850, 'focus another window', lose_focus)
        later(900, 'focus loss off', lambda: check('actual X11 focus loss sends off',
                                                  latest() & (ui.ARM | 2047) == 0))
        later(915, 'regain focus', regain_focus)
        later(960, 'focus does not rearm', lambda: check('focus restoration stays unarmed',
                                                       not latest() & ui.ARM))
        later(975, 'T after focus', lambda: tap('t'))
        later(1020, 'focus T recovery', lambda: check('explicit T restores input after focus recovery',
                                                     bool(latest() & ui.ARM)))
        later(1035, 'forbidden armed mode change', lambda: tap('2'))
        later(1080, 'armed mode fixed', lambda: check('mode remains wheels while armed',
                                                    latest() >> 12 & 7 == 0))
        later(1090, 'stop before mode change', lambda: tap('Escape'))
        later(1130, 'select tracks', lambda: tap('2'))
        later(1175, 'track mode encoded', lambda: check('unarmed track selection encoded',
                                                       latest() >> 12 & 7 == 1 and not latest() & ui.ARM))
        later(1190, 'track unlock', lambda: tap('t'))
        later(1230, 'track forward', lambda: (down('space'), down('w')))
        later(1275, 'track forward encoded', lambda: check('track mode Space+W encoded',
                                                         latest() >> 12 & 7 == 1 and latest() & 1025 == 1025))
        later(1290, 'track stop', lambda: tap('Escape'))
        later(1320, 'release track keys', lambda: (up('w'), up('space')))
        later(1340, 'select leg observer', lambda: tap('3'))
        later(1380, 'leg rejected arm', lambda: (tap('t'), down('r'), down('f')))
        later(1425, 'leg no output', lambda: check('observer mode never encodes ARM or R/F motion',
                                                 latest() >> 12 & 7 == 2 and not latest() & (ui.ARM | 256 | 512)))
        later(1440, 'leg observer stop', lambda: tap('Escape'))
        later(1480, 'select wheels again', lambda: tap('1'))
        later(1520, 'last unlock', lambda: tap('t'))
        later(1560, 'last forward', lambda: (down('space'), down('w')))
        later(1605, 'armed close setup', lambda: check('window closes while motion input is held',
                                                     latest() & (ui.ARM | 1024 | 1) == ui.ARM | 1024 | 1))
        later(1620, 'uppercase modifier press', lambda: (up('w'), down('Shift_L'), down('W')))
        later(1665, 'uppercase modifier encoded', lambda: check('Shift and uppercase W encode held movement',
                                                               latest() & (16 | 1) == 17))
        later(1670, 'modifier released before movement', lambda: (up('Shift_L'), up('w')))
        later(1715, 'lowercase release clears uppercase press', lambda: check('lowercase release clears uppercase W and Shift',
                                                                             latest() & (16 | 1) == 0))
        later(1720, 'close with direction held', lambda: down('w'))
        later(1765, 'close setup after modifier', lambda: check('direction can be pressed again after modifier release',
                                                                latest() & (ui.ARM | 1024 | 1) == ui.ARM | 1024 | 1))
        later(1790, 'window close', root.destroy)
        root.after(4500, lambda: (failures.append('GUI deadline exceeded'), root.destroy()))
        return root

    with patch.object(tk, 'Tk', root_factory), patch.object(ui, 'Controls', controls_factory):
        ui.run(backend)
    check('close sends final off word', bool(backend.words) and not backend.words[-1] & (ui.ARM | 2047))
    check('no hardware module loaded', not any(k == 'pyocd' or k.startswith('pyocd.') for k in sys.modules))
    expected = {
        'forward down': lambda w: w & (ui.ARM | 1024 | 1) == ui.ARM | 1024 | 1,
        'release W': lambda w: w & 3 == 2,
        'release movement': lambda w: not w & (1024 | 3),
        'Escape': lambda w: not w & (ui.ARM | 2047),
        'right release': lambda w: not (w >> 16 & 255),
        'focus another window': lambda w: not w & ui.ARM,
        'modifier released before movement': lambda w: not w & (16 | 1),
        'window close': lambda w: not w & (ui.ARM | 2047),
    }
    latencies = {}
    if not failures:
        for name, predicate in expected.items():
            at = event_times[name]
            transmitted = next((stamp for stamp, word in zip(backend.timestamps, backend.words)
                                if stamp >= at and predicate(word)), None)
            check(name + ' encoded within 50ms on this offline run',
                  transmitted is not None and transmitted - at < .05)
            latencies[name] = round((transmitted - at) * 1000, 3)
    result = dict(scope='键鼠离线验证，仅测试真实 Tk/X11 事件到编码输入，不代表实板或电机通过',
                  passed=not failures, checks=checks, failures=failures,
                  duration_s=round(monotonic() - start, 3),
                  frames=len(backend.words), encoded_words=backend.words, latency_ms=latencies,
                  times_ms=[round((t - start) * 1000, 3) for t in backend.timestamps])
    if output:
        output = Path(output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    summary = {k: v for k, v in result.items() if k not in ('encoded_words', 'times_ms')}
    if output:
        summary['record'] = str(output)
    else:
        summary['encoded_words'] = backend.words
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if result['passed'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--private-child', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    return exercise(args.output) if args.private_child else isolated_child(args.output)


if __name__ == '__main__':
    raise SystemExit(main())
