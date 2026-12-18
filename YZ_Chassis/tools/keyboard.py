"""Foreground control for the YZ chassis. Defaults to the offline C simulator."""
import argparse
import ctypes as ct
import math
from pathlib import Path
from time import monotonic

ROOT = Path(__file__).resolve().parents[2]
KEYS = dict(zip("wsad", (1, 2, 4, 8)))
KEYS.update(shift_l=16, shift_r=16, control_l=32, control_r=32,
            q=64, e=128, r=256, f=512, space=1024, g=32768)
ARM = 2048
STEP_200 = 4
PROFILES = {0: "四轮平移", 1: "履带与后腿慢动", STEP_200: "上阶 200 mm"}
PROFILE_KEYS = {"1": 0, "2": 1, "5": STEP_200}
STAGES = ("锁定", "待解锁", "启动中", "平地行驶", "慢动", "等待上阶",
          "寻找台沿", "抬升", "越过台沿", "放下导轮", "确认导轮承重",
          "收腿", "后轮上台", "调平", "确认后轮登顶", "完成", "故障",
          "核对保护与姿态", "使能后独立复读", "等待双腿试验", "双腿伸出",
          "静止保持", "确认回落条件", "受控回落", "确认卸载与承托", "核对失能与静止")
REASONS = ("正常", "标定", "输入失联", "联锁", "缺少腿组", "启动超时", "初始姿态",
           "双腿不同步", "动作超时", "行程", "控制器", "CAN 发送", "达妙反馈",
           "功率", "腿部滞后", "履带滞后", "接触异常", "缺轮", "CAN 接收",
           "保护参数或反馈越限", "承重或漂移异常", "支撑条件失效", "回包异常", "失能未确认")
BENCH = {"free": ("cboard_yz_pair_free", 0x594b3301, "双腿空载同步", 1),
         "up": ("cboard_yz_pair_up", 0x594b3304, "双腿空载先上收", 1),
         "load": ("cboard_yz_pair_load", 0x594b3302, "双腿承重回落", 1),
         "step": ("cboard_yz_keyboard_full", 0x594b3308, "整车上阶 200 mm", STEP_200)}


def encode(seq, profile=0, armed=False, keys=(), dx=0):
    if profile not in PROFILES:
        raise ValueError("键鼠版仅支持平地、慢动和 200 mm 上阶")
    word = ((seq & 255) << 24) | (profile << 12)
    if armed:
        word |= ARM | ((max(-32, min(32, dx)) & 255) << 16)
        for key in keys:
            word |= KEYS.get(key, 0)
    return word


class Simulation:
    full = True
    label = "离线仿真 · 四轮低速 / 八电机虚拟标定"

    def __init__(self, path):
        self.lib = ct.CDLL(str(Path(path).resolve()))
        self.lib.yz_keys_init.argtypes = [ct.c_uint]
        self.lib.yz_keys_tick.argtypes = [ct.c_uint32, ct.POINTER(ct.c_float)]
        self.lib.yz_keys_tick.restype = ct.c_uint32
        self.values = (ct.c_float * 8)()
        self.profile = None

    def send(self, word):
        profile = (word >> 12) & 7
        if self.profile != profile and not word & ARM:
            if not self.lib.yz_keys_init(profile):
                raise RuntimeError("仿真初始化失败")
            self.profile = profile
        for _ in range(4):  # 16 ms per desktop frame, four 4 ms motion ticks
            status = self.lib.yz_keys_tick(word, self.values)
            if status == 0xffffffff:
                raise RuntimeError("仿真模型停止")
        return status

    def details(self):
        x, y, yaw, _, _, guide, rear, _ = self.values
        if self.profile == STEP_200:
            return f"导轮承重 {bool(guide)}    后轮登顶 {bool(rear)}    前轴 x {x:+.3f} m"
        return f"x {x:+.3f} m    y {y:+.3f} m    航向 {math.degrees(yaw):+.1f}°"


def verified_symbol(elf, target, name, length):
    from elftools.elf.elffile import ELFFile
    with elf.open("rb") as stream:
        image = ELFFile(stream)
        symbols = image.get_section_by_name(".symtab").get_symbol_by_name(name)
        if not symbols or len(symbols) != 1 or symbols[0]["st_size"] != length:
            raise ValueError(f"ELF 变量 {name} 不存在或长度不符")
        addr = symbols[0]["st_value"]
        if addr % 4 or not 0x20000000 <= addr <= 0x20020000 - length:
            raise ValueError(f"{name} 地址超出 F407 SRAM")
        # 复位后旧 RAM 可能保留签名。先比对本地 ELF 的 Flash 内容。
        checked = False
        for segment in image.iter_segments():
            if segment["p_type"] != "PT_LOAD" or not segment["p_filesz"]:
                continue
            base, size = segment["p_paddr"], segment["p_filesz"]
            if not 0x08000000 <= base <= 0x08100000 - size:
                raise ValueError("映像超出 F407 Flash")
            if bytes(target.read_memory_block8(base, size)) != segment.data():
                raise RuntimeError("板载固件与本地 ELF 不匹配，拒绝写入")
            checked |= base == 0x08000000
        if not checked:
            raise ValueError("找不到 Flash 映像")
        return addr


def mailbox_address(elf, target):
    return verified_symbol(elf, target, "yz_dap", 12)


def probe_for(probes, suffix):
    matches = [p for p in probes if p.unique_id.lower().endswith(suffix.lower())]
    if len(suffix) < 4 or len(matches) != 1:
        raise ValueError("请提供至少四位且唯一匹配的 DAP 序列号尾号")
    return matches[0]


class SaLocked(RuntimeError):
    """接收机已收回许可，界面继续发送关停帧。"""


class Dap:
    def __init__(self, target, addr, full, bench=None):
        self.target, self.addr, self.full = target, addr, full
        self.bench = bench or ("step" if full else None)
        if self.bench:
            _, self.expected, title, self.fixed = BENCH[self.bench]
        else:
            self.expected, title, self.fixed = 0x594b3204, "仅四轮", 0
        self.label = "实车 DAP · " + title
        self.pending = None
        self.check()

    def check(self):
        magic, _, status = self.target.read_memory_block32(self.addr, 3)
        if magic != self.expected:
            raise RuntimeError("键鼠固件签名或标定状态不匹配，拒绝写入")
        self.sa = (status >> 20) & 3
        return status

    def send(self, word):
        status = self.check()
        if word & ARM:
            if self.sa != 3:
                raise SaLocked(self.details())
            if (self.pending is None or status >> 24 != self.pending or
                    ((word >> 12) & 7) != self.fixed):
                raise RuntimeError("控制帧未确认或档位无效")
        self.target.write32(self.addr + 4, word)
        self.target.flush()
        self.pending = word >> 24
        return status

    def details(self):
        return ("ET08 信号无效或已超时", "摇杆回中，SD 向下，SA 先下后上",
                "SA 关停，确认安全后再上拨", "SA 已允许，随时可下拨关停")[self.sa]


def stage_name(stage, up_first=False):
    if up_first:
        return {20: "双腿上收", 22: "确认下放条件", 23: "受控下放", 24: "确认回程停稳"}.get(stage, STAGES[stage])
    return STAGES[stage]


def run_dap(suffix, full, pair=None):
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    bench = pair or ("step" if full else None)
    name = BENCH[bench][0] if bench else "cboard_yz_keyboard"
    elf = ROOT / ".pio/build" / name / "firmware.elf"
    probe = probe_for(ConnectHelper.get_all_connected_probes(blocking=False), suffix)
    with Session(probe, target_override="cortex_m", connect_mode="attach", no_config=True,
                 auto_unlock=False, resume_on_disconnect=False, frequency=1000000) as session:
        target = session.target
        if target.get_state() != Target.State.RUNNING or target.read32(0xe0042000) & 0xfff != 0x413:
            raise RuntimeError("目标未运行或芯片不匹配")
        run(Dap(target, mailbox_address(elf, target), bool(bench), bench))


class Controls:
    def __init__(self):
        self.seq = self.profile = self.stage = 0
        self.stop()

    def stop(self):
        self.armed = False
        self.keys = set()
        self.dx = 0
        self.filtered_dx = 0.
        self.mouse = None

    def press(self, key, full):
        if key in ("escape", "pause", "x"):
            self.stop()
        elif key == "t" and not self.armed and self.stage == 1 and not self.keys and self.mouse is None:
            self.armed = True
        elif not self.armed and full and key in PROFILE_KEYS:
            self.profile = PROFILE_KEYS[key]
            self.stage = 0
        elif key in KEYS:
            self.keys.add(key)

    def frame(self, link):
        self.seq = (self.seq + 1) & 255
        # 稀疏的鼠标事件会让限加速度环在两个采样间反复刹车。
        # 短时平滑相邻位移，松开右键、空格或切换到 Q/E 时立即清空。
        if self.mouse is not None and "space" in self.keys and not self.keys.intersection(("q", "e")):
            self.filtered_dx = .55 * self.filtered_dx + .45 * max(-32, min(32, self.dx))
        else:
            self.filtered_dx = 0.
        try:
            status = link.send(encode(self.seq, self.profile, self.armed, self.keys, round(self.filtered_dx)))
        except SaLocked:
            self.stop()
            status = link.send(encode(self.seq, self.profile))
        self.dx = 0
        self.stage = status & 255
        if self.stage == 16 or (self.stage in (15, 25) and getattr(link, "bench", None)):
            self.stop()
        return status


def run(link):
    import tkinter as tk
    root = tk.Tk()
    root.title("重装  /  " + link.label)
    root.configure(bg="#101924")
    controls = Controls()
    bench = getattr(link, "bench", None)
    if bench:
        controls.profile = link.fixed
    pressed = set()
    releases = {}
    last = monotonic()
    fault = ""

    def line(text, size=13, color="#d2deec"):
        label = tk.Label(root, text=text, fg=color, bg="#101924",
                         font=("sans", size), anchor="w", padx=26, pady=6)
        label.pack(fill="x")
        return label

    line(link.label, 14, "#38dbcb" if isinstance(link, Simulation) else "#ffad65")
    title = line("等待连接", 22)
    info = line("")
    alert = line("", 13, "#ffad65")
    if bench:
        line("固定试验档    收到承托或回落确认提示后，先松开空格和 G")
        line("现场确认条件满足后，按住空格并轻按 G    不允许带方向键")
    elif link.full:
        line("关停选档    1 平地    2 慢动    5 上阶 200 mm")
        line("慢动    W S 进退    R F 伸收腿    上阶两处确认须分别松开再按空格")
    line("T 解锁    按住空格运行    松开减速或暂停    Esc / X 关停", 14, "#ffffff")
    if not bench:
        line("W A S D 移动    Q E 转向    按住鼠标右键横移转向    Shift 快    Ctrl 慢")
    held = line("", 12, "#80b2ed")

    def keydown(e):
        key = e.keysym.lower()
        if key in releases:
            root.after_cancel(releases.pop(key))
        if key not in pressed and not (key == "t" and pressed):
            pressed.add(key)
            controls.press(key, link.full and not bench)

    def keyup(e):
        key = e.keysym.lower()

        def release():
            releases.pop(key, None)
            pressed.discard(key)
            controls.keys.discard(key)

        # X11 长按会产生相邻的松开/按下事件，不能当作上阶确认。
        if key not in releases:
            releases[key] = root.after_idle(release)

    def motion(e):
        if controls.mouse is not None:
            if controls.armed and controls.profile == 0 and "space" in controls.keys:
                controls.dx += e.x_root - controls.mouse
            controls.mouse = e.x_root

    def stop(event=None):
        controls.stop()
        pressed.clear()

    def tick():
        nonlocal last, fault
        now = monotonic()
        if now - last >= .08 or root.focus_displayof() is None:
            stop()
        last = now
        try:
            status = controls.frame(link)
            stage = controls.stage
            reason = (status >> 8) & 255
            if stage == 16:
                fault = f"上次故障   {REASONS[reason]}    缺轮位图 0x{(status >> 16) & 15:X}"
            elif controls.armed:
                fault = ""
            mode = BENCH[bench][2] if bench else PROFILES[controls.profile]
            title.config(text=f"{mode}    {stage_name(stage, bench == 'up')}")
            info.config(text=link.details())
            msg = fault
            if bench and (stage in (10, 14, 22, 24) or
                          (stage in (20, 23) and status & (1 << 23))):
                msg = ("核对现场条件，按住空格并轻按 G" if status & (1 << 22)
                       else "松开空格和 G，等待停稳与承托核对")
            elif not bench and stage in (10, 14):
                msg = "请目视确认支撑，停稳后松开再按空格"
            alert.config(text=msg)
            held.config(text=("已解锁请求  " if controls.armed else "关停  ") +
                        "  ".join(sorted(controls.keys)))
        except Exception as exc:
            stop()
            title.config(text="输入已停止，请重新连接")
            alert.config(text=str(exc))
            try:
                controls.frame(link)
            except Exception:
                pass  # 板端还会独立检查 100 ms 超时
            return
        root.after(max(1, 16 - int((monotonic() - now) * 1000)), tick)

    root.bind("<KeyPress>", keydown)
    root.bind("<KeyRelease>", keyup)
    root.bind("<ButtonPress-3>", lambda e: setattr(controls, "mouse", e.x_root))
    root.bind("<B3-Motion>", motion)
    root.bind("<ButtonRelease-3>", lambda e: setattr(controls, "mouse", None))
    root.bind("<FocusOut>", stop)
    root.bind("<Unmap>", stop)
    root.after(0, tick)
    try:
        root.mainloop()
    finally:
        stop()
        controls.frame(link)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--sim", type=Path, default=ROOT / "build/libyz_keys.so")
    group.add_argument("--dap", metavar="SERIAL_SUFFIX", help="实车 DAP 序列号尾号")
    tests = parser.add_mutually_exclusive_group()
    tests.add_argument("--full", action="store_true", help="实车 200 mm 上阶标定版")
    tests.add_argument("--pair", choices=["free", "load", "up"], help="实车双腿专用标定版")
    args = parser.parse_args()
    if args.dap:
        run_dap(args.dap, args.full, args.pair)
    elif args.full or args.pair:
        parser.error("实车试验要求 --dap")
    else:
        run(Simulation(args.sim))


if __name__ == "__main__":
    main()
