#!/usr/bin/env python3
"""板1 DAP 虚拟串口四轮联检。默认观察，--drive 才能按住方向持续驱动。"""
import argparse
import binascii
import struct
import time
from dataclasses import dataclass
from pathlib import Path

POSITIONS = ("RF", "LF", "LR", "RR")
NAMES = ("右前 1", "左前 2", "左后 3", "右后 4")
WHEEL_REASONS = ("stall", "reverse", "wheel_limit", "overcurrent", "continuity")
SEQUENCE_REASONS = ("seq_used", "seq_token", "seq_expired")
CSV_HEADER = ("host_s,profile,token,replies,state,reason,ready,fresh,zeros," +
              ",".join(f"{pos}_{v}" for pos in POSITIONS for v in ("target", "rpm", "cmd", "current", "temp")) +
              ",fault_id,fault_target,fault_rpm,fault_prev_cmd,fault_current,fault_temp"
              ",seq_rx_token,seq_board_token,seq_available,seq_report_age_us,seq_op,seq_prev_op,seq_reply_age_us"
              ",leg_state,leg_fault,leg_fresh,legL_status,legR_status,legL_x_mrad,legR_x_mrad"
              ",legL_cmd_cNm,legR_cmd_cNm,track_fresh,trackL_status,trackR_status\n")
DRIVE_PROFILE = "SPEED5"
REPLY_STALE_US = 100_000
TRANSLATIONS = ("F", "B", "J", "K", "Q", "E", "1", "2", "3", "4", "5", "6", "7", "8", "M", "N", "O", "T", "a", "b", "c", "d", "e", "f", "g", "h")
COMBINED = {("F", "Q"): "1", ("F", "E"): "2", ("B", "Q"): "3", ("B", "E"): "4",
            ("J", "Q"): "5", ("J", "E"): "6", ("K", "Q"): "7", ("K", "E"): "8"}
DIAGONAL = {("F", "J"): "M", ("F", "K"): "N", ("B", "J"): "O", ("B", "K"): "T"}
DIAGONAL_ROTATION = {("M", "Q"): "a", ("N", "Q"): "b", ("O", "Q"): "c", ("T", "Q"): "d",
                     ("M", "E"): "e", ("N", "E"): "f", ("O", "E"): "g", ("T", "E"): "h"}
TRANSITION_BRIDGES = {
    ("M", "N"): "F", ("N", "M"): "F", ("O", "T"): "B", ("T", "O"): "B",
    ("1", "2"): "F", ("2", "1"): "F", ("3", "4"): "B", ("4", "3"): "B",
    ("5", "6"): "J", ("6", "5"): "J", ("7", "8"): "K", ("8", "7"): "K",
}
MOTION_AXES = {
    "F": (1, 0, 0), "B": (-1, 0, 0), "J": (0, 1, 0), "K": (0, -1, 0),
    "Q": (0, 0, 1), "E": (0, 0, -1),
    "1": (1, 0, 1), "2": (1, 0, -1), "3": (-1, 0, 1), "4": (-1, 0, -1),
    "5": (0, 1, 1), "6": (0, 1, -1), "7": (0, -1, 1), "8": (0, -1, -1),
    "M": (1, 1, 0), "N": (1, -1, 0), "O": (-1, 1, 0), "T": (-1, -1, 0),
    "a": (1, 1, 1), "b": (1, -1, 1), "c": (-1, 1, 1), "d": (-1, -1, 1),
    "e": (1, 1, -1), "f": (1, -1, -1), "g": (-1, 1, -1), "h": (-1, -1, -1),
}
STATES = {"J": "左平移", "K": "右平移", "Q": "左旋", "E": "右旋", "L": "锁定", "A": "已解锁，等待方向", "F": "前进", "B": "后退", "D": "减速停车",
          "1": "前进并左旋", "2": "前进并右旋", "3": "后退并左旋", "4": "后退并右旋", "5": "左移并左旋", "6": "左移并右旋", "7": "右移并左旋", "8": "右移并右旋",
          "M": "左前斜移", "N": "右前斜移", "O": "左后斜移", "T": "右后斜移",
          "a": "左前斜移并左旋", "b": "右前斜移并左旋", "c": "左后斜移并左旋", "d": "右后斜移并左旋",
          "e": "左前斜移并右旋", "f": "右前斜移并右旋", "g": "左后斜移并右旋", "h": "右后斜移并右旋"}
REPORT_PREFIXES = (b"SPEED1,", b"SPEED2,", b"SPEED3,", b"SPEED4,", b"SPEED5,")
REASONS = {"boot": "上电", "none": "正常", "stop": "已停止", "limit": "解锁等待超时",
           "timeout": "电脑回包超时", "seq_used": "本轮序号已使用或撤销",
           "seq_token": "回包序号与板端当前序号不符", "seq_expired": "本轮报告已满 60 ms",
           "sequence": "旧版回包重复或过期", "crc": "校验失败",
           "uart": "串口失步", "command": "指令顺序错误", "feedback": "四轮反馈缺失或不同步",
           "can": "CAN1 异常", "tx": "CAN1 发送失败", "submit": "CAN1 提交失败",
           "continuity": "编码器计数不连续", "wheel_limit": "超速或过温", "reverse": "转向相反", "stall": "轮速过低",
           "overcurrent": "反馈电流持续过高", "power": "功率输入无效或达到硬限", "brake_limit": "减速超时",
           "moving": "解锁后车轮移动", "timing": "任务间隔超限", "kinematics": "逆解失败"}


def packet(op, token=0, shift=False, leg_action=0):
    """发送底盘操作与独立后腿动作标志，1=抬腿，2=收腿。"""
    operation = op.encode("ascii")[0] | (0x80 if shift else 0)
    header = {1: 0xA6, 2: 0xA7}.get(leg_action, 0xA8)
    body = struct.pack(">BBI", header, operation, token)
    return body + struct.pack(">H", binascii.crc_hqx(body, 0xFFFF))


def extract_report_frames(buffer):
    """按换行或连续 SPEED 标记拆出报告，兼容 DAP CDC 合并换行的旧固件输出。"""
    if b"\n" in buffer:
        parts = buffer.split(b"\n")
        return [part.rstrip(b"\r") for part in parts[:-1]], parts[-1]
    positions = sorted({position for prefix in REPORT_PREFIXES
                        for position in range(len(buffer))
                        if buffer.startswith(prefix, position)})
    if len(positions) < 2:
        return [], buffer
    start = positions[0]
    frames = [buffer[positions[index]:positions[index + 1]]
              for index in range(len(positions) - 1)]
    return frames, buffer[positions[-1]:] if start == 0 else buffer[positions[-1]:]


LINK_HEADER = ("rx_host_s,tx_start_s,tx_return_s,event,op,tx_token,rx_token,replies,lines,bytes_written,"
               "max_read_gap_us\n")


def write_traced(port, frame, trace, received=None, sample=None, lines=0, max_read_gap_us=None):
    """记录收行时刻、完整行数、串口写入时刻和两份报告间最大的读轮询间隔（µs）。"""
    start = time.monotonic()
    count = None
    try:
        count = port.write(frame)
        if count != len(frame):
            raise OSError("串口指令只写入部分字节")
    finally:
        if trace is not None:
            rx = "" if received is None else f"{received:.6f}"
            trace.write(f"{rx},{start:.6f},{time.monotonic():.6f},"
                        f"{'reply' if sample is not None else 'input'},{chr(frame[1])},"
                        f"{int.from_bytes(frame[2:6], 'big')},"
                        f"{sample.token if sample is not None else ''},"
                        f"{sample.replies if sample is not None else ''},{lines},"
                        f"{count if count is not None else ''},{max_read_gap_us if max_read_gap_us is not None else ''}\n")


@dataclass
class Sample:
    """四轮按 ID1 至 ID4 排列，旧版没有反馈电流、温度和保护快照。"""
    token: int
    replies: int
    state: str
    reason: str
    ready: bool
    fresh: int
    zeros: int
    wheels: list
    fault: tuple = ()
    profile: str = "SPEED1"
    sequence: tuple = ()
    leg_diagnostics: tuple = ()

    def fault_text(self):
        """将触发保护瞬间的数据单独显示，避免与停止后的实时零指令混淆。"""
        if self.sequence:
            rx, board, available, age, op, previous, reply_age = self.sequence
            return (f"锁定瞬间 · 收到 {op} {rx} · 板端 {board} · 可用 {available} · 前一操作 {previous or '无'}\n"
                    f"本轮报告 {age / 1000:.3f} ms · 回包所指报告 {reply_age / 1000:.3f} ms")
        if not self.fault:
            return "旧版固件未记录触发轮位" if self.reason in WHEEL_REASONS else ""
        wheel, target, rpm, cmd, current, temp = self.fault
        return (f"停机瞬间 · {NAMES[wheel - 1]} · 目标 {target} / 实测 {rpm} rpm\n"
                f"最近计算指令 {cmd} raw · 电调反馈 {current} raw · {temp} ℃")

    def csv_row(self, host_time):
        """各版报告写成同一组列，旧版缺失的测量值留空。"""
        values = [f"{host_time:.3f}", self.profile,
                  self.token, self.replies, self.state, self.reason, int(self.ready), self.fresh, self.zeros]
        for wheel in self.wheels:
            values.extend(wheel)
            values.extend([""] * (5 - len(wheel)))
        values.extend(self.fault or [""] * 6)
        values.extend(self.sequence or [""] * 7)
        values.extend(self.leg_diagnostics or [""] * 12)
        return ",".join(map(str, values)) + "\n"

    def leg_text(self):
        """显示板端后腿状态、故障、位置、力矩给定及履带反馈。"""
        if not self.leg_diagnostics:
            return "腿/履带诊断字段缺失"
        (state, fault, leg_fresh, left_status, right_status, left_x, right_x,
         left_tq, right_tq, track_fresh, left_track, right_track) = self.leg_diagnostics
        states = ("IDLE", "PRECHECK", "ENABLE", "PRELOAD", "HOME", "EXTEND",
                  "HOLD", "LOWER", "UNLOAD", "DISABLING", "DONE", "FAULT")
        faults = ("NONE", "FEEDBACK", "TEMP", "TORQUE", "SKEW", "STALL", "LIMIT",
                  "ESTOP", "ATTITUDE", "DISABLE", "CONFIG", "STATUS")
        state_name = states[state] if state < len(states) else str(state)
        fault_name = faults[fault] if fault < len(faults) else str(fault)
        return (f"腿 {state_name}/{fault_name} · 新鲜 0x{leg_fresh:X} · 状态 {left_status}/{right_status} · "
                f"位置 {left_x / 1000:.3f}/{right_x / 1000:.3f} rad · 给定 {left_tq / 100:.2f}/{right_tq / 100:.2f} N·m · "
                f"履带新鲜 0x{track_fresh:X} 状态 {left_track}/{right_track}")

    @classmethod
    def parse(cls, line):
        """只识别速度专项的完整报告，拒绝其他镜像及截断的串口数据。"""
        f = line.decode("ascii").strip().split(",")
        if ((f[0], len(f)) not in (("SPEED1", 20), ("SPEED2", 34), ("SPEED3", 34), ("SPEED4", 34),
                                  ("SPEED5", 34), ("SPEED5", 40), ("SPEED5", 46), ("SPEED5", 52))
                or (f[3] in ("J", "K") and f[0] not in ("SPEED4", "SPEED5"))
                or (f[3] in ("Q", "E") and f[0] != "SPEED5")
                or (f[3] in "12345678MNOT" and f[0] != "SPEED5")
                or f[3] not in STATES or f[4] not in REASONS
                or f[5] not in ("0", "1") or not 0 <= int(f[1]) <= 0xFFFFFFFF
                or not 0 <= int(f[6]) <= 15 or not 0 <= int(f[7]) <= 3):
            raise ValueError("无效的板1速度报告")
        width = 3 if f[0] == "SPEED1" else 5
        fault = ()
        sequence = ()
        if len(f) in (40, 52):
            rx, board, available, age, op, previous = map(int, f[34:40])
            if (f[3] != "L" or f[4] not in SEQUENCE_REASONS or available not in (0, 1)
                    or not all(0 <= value <= 0xFFFFFFFF for value in (rx, board, age))
                    or not all(0 <= value <= 255 for value in (op, previous))):
                raise ValueError("回包时序快照无效")
            # token 是板端微秒时标低 32 位。按相同位宽计算，允许跨一次回绕。
            reply_age = (board + age - rx) & 0xFFFFFFFF
            commands = TRANSLATIONS + ("P", "V", "H", "R", "X")
            sequence = (rx, board, available, age, chr(op) if chr(op) in commands else f"0x{op:02X}",
                        chr(previous) if chr(previous) in commands else "", reply_age)
        leg_diagnostics = ()
        if len(f) in (46, 52):
            offset = 40 if len(f) == 52 else 34
            data = tuple(map(int, f[offset:offset + 12]))
            (leg_state, leg_fault, leg_fresh, left_status, right_status, left_x, right_x,
             left_tq, right_tq, track_fresh, left_track, right_track) = data
            if (leg_state > 11 or leg_fault > 11 or leg_fresh > 3 or track_fresh > 3
                    or left_status > 15 or right_status > 15 or left_track > 15 or right_track > 15
                    or not (-1000 <= left_x <= 1000 and -1000 <= right_x <= 1000)
                    or not (-3000 <= left_tq <= 3000 and -3000 <= right_tq <= 3000)):
                raise ValueError("腿/履带诊断字段无效")
            leg_diagnostics = data
        if width == 5:
            data = tuple(map(int, f[28:34]))
            if f[4] in WHEEL_REASONS:
                if f[3] != "L" or not 1 <= data[0] <= 4:
                    raise ValueError("保护轮位或锁定状态无效")
                fault = data
            elif any(data):
                raise ValueError("无单轮故障时快照应为空")
        return cls(int(f[1]), int(f[2]), f[3], f[4], f[5] == "1", int(f[6]), int(f[7]),
                   [tuple(map(int, f[i:i+width])) for i in range(8, 8 + 4*width, width)], fault, f[0], sequence,
                   leg_diagnostics)


class Control:
    """握手正常且板端就绪时，方向键可直接触发单次自动解锁。"""
    def __init__(self, drive):
        self.drive = drive
        self.last = None
        self.link = False
        self.pending = None
        self.transition_from = None
        self.transition_next = None
        self.last_reply_progress_token = None
        self.shift_held = False
        self.leg_action = 0
        self.stop()

    def command(self, op, token=None):
        """保持底盘操作符，并在操作字节最高位携带 Shift 状态。"""
        # 键盘边沿和受控停车也必须引用最近一份板端报告序号。
        # token=0 只用于尚未收到任何报告的急停 X 帧，不能拿来提交普通命令。
        if token is None:
            token = self.last.token if self.last is not None else 0
        return packet(op, token, self.shift_held and self.drive, self.leg_action)

    def stop(self):
        """撤销本机许可和按住状态，返回无需序号的停止帧。"""
        self.shift_held = False
        self.op = "P"
        self.pending = None
        self.transition_from = None
        self.transition_next = None
        return packet("X")

    def press(self, direction):
        """锁定且就绪时先请求解锁，已解锁时直接提交方向。"""
        if (not self.drive or not self.link or self.last is None
                or self.last.profile != DRIVE_PROFILE or direction not in TRANSLATIONS):
            return
        if self.last.state == "L" and self.last.ready and self.op in ("P", "H"):
            self.pending = direction
            self.op = "A"
        elif self.last.state == "A" and self.op == "P":
            self.op = direction
        elif self.op == "H" and self.last.state == "A":
            self.op = direction

    def select(self, direction):
        """兼容方向直接切换，不能安全直切时先受控停车并排队重启。"""
        if self.pending is not None:
            self.pending = direction
        elif self.op == "D":
            self.transition_next = direction
        elif self.op in TRANSLATIONS and self.op != direction:
            current = self.last.state if self.last is not None else self.op
            bridge = TRANSITION_BRIDGES.get((current, direction))
            if bridge is not None:
                self.transition_from = current
                self.transition_next = direction
                self.op = bridge
            elif current == "A" or self.motion_compatible(current, direction):
                if self.transition_next is None:
                    if self.transition_from is None:
                        self.transition_from = self.op
                    self.op = direction
            elif self.transition_next is None:
                self.transition_next = direction
                self.transition_from = current
                self.op = "D"
                return self.command("R")
        else:
            self.press(direction)
        return None

    @staticmethod
    def motion_compatible(current, target):
        """镜像板端规则，只直切共享同向运动轴的目标。"""
        from_axes = MOTION_AXES.get(current)
        to_axes = MOTION_AXES.get(target)
        if from_axes is None or to_axes is None:
            return False
        if any(old and new and old != new for old, new in zip(from_axes, to_axes)):
            return False
        return any(old and old == new for old, new in zip(from_axes, to_axes))

    def release(self):
        """松开最后一个方向键时请求受控停车。"""
        if self.op in TRANSLATIONS and self.last.profile == DRIVE_PROFILE and self.last.state in TRANSLATIONS:
            self.op = "D"
            self.transition_from = None
            self.transition_next = None
            return self.command("R")
        return self.stop()

    def reply(self, sample):
        """每份报告仅回应一次。上一次回包未获确认或状态异常，撤销请求。"""
        same_profile = self.last is not None and self.last.profile == sample.profile
        reply_delta = ((sample.replies - self.last.replies) & 0xFFFFFFFF) if same_profile else 0
        if same_profile and 0 < reply_delta < 0x80000000:
            self.last_reply_progress_token = sample.token
            self.link = True
        elif same_profile and reply_delta == 0 and self.link and self.last_reply_progress_token is not None:
            reply_age = (sample.token - self.last_reply_progress_token) & 0xFFFFFFFF
            self.link = reply_age <= REPLY_STALE_US
        else:
            self.link = False
        self.last = sample
        if sample.profile != DRIVE_PROFILE or not self.drive:
            self.stop()
            return packet("P", sample.token)
        queued_rearm = self.op == "D" and self.transition_next is not None
        if not self.link or sample.fresh != 15 or (sample.zeros and not queued_rearm):
            self.stop()
        if self.shift_held and self.op == "P":
            return self.command("P", sample.token)
        if self.op == "H" and sample.state in ("L", "A"):
            return self.command("H", sample.token)
        if sample.state == "L":
            if self.op == "A" and sample.ready:
                return self.command("V", sample.token)
            if self.transition_next is not None and sample.ready:
                self.pending, self.transition_next = self.transition_next, None
                self.op = "A"
                return self.command("V", sample.token)
            if self.transition_next is not None:
                return self.command("P", sample.token)
            self.stop()
        elif sample.state == "A" and self.op == "A":
            if self.pending is not None:
                direction, self.pending = self.pending, None
                self.op = direction
                return self.command(direction, sample.token)
            self.op = "H"
            return self.command("H", sample.token)
        elif self.op in TRANSLATIONS and sample.state in TRANSLATIONS:
            if sample.state == self.op:
                self.transition_from = None
                if self.transition_next is not None:
                    self.op, self.transition_next = self.transition_next, None
            elif self.transition_from != sample.state:
                self.stop()
        elif self.op == "D" and sample.state == "D":
            return self.command("H", sample.token)
        elif self.op == "D" or (sample.state != "A" and sample.state != self.op):
            self.stop()
        return self.command(self.op, sample.token)


class InputMonitor:
    """跟踪窗口收到的键鼠事件，按键边沿由调用方选择是否接入驱动。"""
    KEY_RELEASE_CONFIRM_MS = 180
    keys = {"w": "前进", "a": "左平移", "s": "后退", "d": "右平移", "q": "左旋", "e": "右旋", "up": "收腿", "down": "抬腿32°"}
    buttons = {1: "左键", 2: "中键", 3: "右键"}

    def __init__(self, window, render, edge=None):
        self.edge = edge
        self.window = window
        self.render = render
        self.held = set()
        self.pending = {}
        self.position = None

    def key(self, name, down, stamp=None):
        """合并系统长按产生的松开/重按事件，确认真实松键后撤销驱动。"""
        name = name.lower()
        if name not in self.keys:
            return
        if down:
            opposite = {"w": "s", "s": "w", "a": "d", "d": "a", "q": "e", "e": "q"}.get(name)
            if opposite is not None and opposite in self.pending:
                self.finish_release(opposite)
        if name in self.pending:
            timer, _ = self.pending[name]
            if not down:
                return
            self.window.after_cancel(timer)
            self.pending.pop(name)
            # Linux/Tk 的长按重复事件可能带不同时间戳，仍应视作原按键保持。
            return
        if down:
            if name not in self.held:
                self.held.add(name)
                if self.edge:
                    self.edge("leg_lower" if name == "up" else ("leg_raise" if name == "down" else name), True)
                self.render()
        elif name in self.held:
            # 等待系统长按重复按下，避免把自动重复误判成真实松键。
            timer = self.window.after(self.KEY_RELEASE_CONFIRM_MS,
                                      lambda: self.finish_release(name))
            self.pending[name] = (timer, stamp)

    def finish_release(self, name):
        """确认真实释放或新一次独立按下前的释放。"""
        self.pending.pop(name, None)
        self.held.discard(name)
        if self.edge:
            self.edge("leg_lower" if name == "up" else ("leg_raise" if name == "down" else name), False)
        self.render()

    def mouse(self, number, down):
        """只记录三个鼠标按键，滚轮事件不作为按键锁存。"""
        if number in self.buttons:
            if down:
                self.held.add(number)
            else:
                self.held.discard(number)
            self.render()

    def clear(self):
        """失焦时清除组合键、鼠标和待处理的释放事件。"""
        for timer, _ in self.pending.values():
            self.window.after_cancel(timer)
        self.pending.clear()
        self.held.clear()
        self.position = None
        self.render()


class DriveInputs:
    """允许一个平移键加一个旋转键，冲突、失焦和急停立即撤销驱动。"""
    def __init__(self, control, write):
        self.control = control
        self.write = write
        self.held = set()
        self.owner = None
        self.active_sources = set()
        self.blocked = False

    def stop(self):
        """清除持有人，但已按住的键必须松开才可再次使用。"""
        self.owner = None
        self.active_sources.clear()
        self.blocked = True
        self.write(self.control.stop())

    def change(self, source, down):
        """重算平移与偏航分量，接受异轴组合并拒绝同轴冲突。"""
        if source == "shift":
            source = "leg_raise"
        if source in ("leg_raise", "leg_lower"):
            if down and self.control.drive:
                self.control.leg_action = 1 if source == "leg_raise" else 2
                self.write(self.control.command(self.control.op))
            elif not down and ((source == "leg_raise" and self.control.leg_action == 1) or
                               (source == "leg_lower" and self.control.leg_action == 2)):
                self.control.leg_action = 0
            return
        if down and source in self.held or not down and source not in self.held:
            return
        if down:
            self.held.add(source)
        else:
            self.held.discard(source)
        if self.blocked:
            if not self.held:
                self.blocked = False
            return

        translate = {"w": "F", "s": "B", "a": "J", "d": "K", "mouse-F": "F", "mouse-B": "B"}
        yaw = {"q": "Q", "e": "E"}
        translations = [translate[key] for key in self.held if key in translate]
        rotations = [yaw[key] for key in self.held if key in yaw]
        diagonal = DIAGONAL.get(tuple(sorted(translations))) if len(translations) == 2 else None
        if len(translations) > 2 or (len(translations) > 1 and diagonal is None) or len(rotations) > 1:
            if self.control.op != "P" or self.control.pending is not None:
                self.stop()
            else:
                self.blocked = True
            return
        profile = self.control.last.profile if self.control.last else ""
        if profile != DRIVE_PROFILE:
            self.active_sources.clear()
            self.owner = None
            return
        if not translations and not rotations:
            self.active_sources.clear()
            self.owner = None
            if self.control.pending is not None:
                self.write(self.control.stop())
            elif self.control.op in TRANSLATIONS:
                self.write(self.control.release())
            return
        if diagonal and rotations:
            direction = DIAGONAL_ROTATION[(diagonal, rotations[0])]
            active = {key for key in self.held if key in translate or key in yaw}
        elif diagonal:
            direction = diagonal
            active = {key for key in self.held if key in translate}
        elif translations and rotations:
            direction = COMBINED[(translations[0], rotations[0])]
            active = {key for key in self.held if key in translate or key in yaw}
        else:
            direction = translations[0] if translations else rotations[0]
            active = {key for key in self.held if key in translate and translations or key in yaw and rotations}
        self.active_sources = active
        self.owner = next(iter(active)) if len(active) == 1 else None
        if self.control.pending is not None:
            self.control.pending = direction
        else:
            frame = self.control.select(direction)
            if frame is not None:
                self.write(frame)


def attach_input_monitor(root, body, key_edge=None, mouse_up=None):
    """在同一面板内显示键鼠状态，保留原有控件的鼠标行为。"""
    import tkinter as tk
    from tkinter import ttk
    box = ttk.LabelFrame(body, text="本机键鼠输入 · 点击此处后测试")
    box.grid(row=11, columnspan=6, sticky="ew", pady=(12, 0))
    badges = {}
    for i, (key, direction) in enumerate(InputMonitor.keys.items()):
        key_label = "↑" if key == "up" else ("↓" if key == "down" else key.upper())
        badges[key] = tk.Label(box, width=9, text=f"{key_label} {direction}")
        badges[key].grid(row=0, column=i, padx=3, pady=3)
    for i, (number, label) in enumerate(InputMonitor.buttons.items()):
        badges[number] = tk.Label(box, width=5, text=label)
        badges[number].grid(row=1, column=i, padx=3, pady=3)
    coords = ttk.Label(box, text="窗口坐标 —")
    coords.grid(row=1, column=3, columnspan=3)
    normal = badges["w"].cget("background")

    def render():
        for key, badge in badges.items():
            badge.config(background="#74ce96" if key in monitor.held else normal)
        coords.config(text="窗口坐标 " + ("%d, %d" % monitor.position if monitor.position else "—"))

    monitor = InputMonitor(root, render, key_edge)
    def motion(event):
        monitor.position = (event.x_root - root.winfo_rootx(), event.y_root - root.winfo_rooty())
        coords.config(text="窗口坐标 %d, %d" % monitor.position)

    # 先观察事件，再交回各控件原有的绑定。即使按钮吞掉点击，也能看到松开。
    tag = "PanelInputMonitor"
    def observe(widget):
        widget.bindtags((tag,) + widget.bindtags())
        for child in widget.winfo_children():
            observe(child)
    observe(root)
    for down, event in ((True, "Press"), (False, "Release")):
        root.bind_class(tag, "<Key%s>" % event,
                        lambda e, d=down: monitor.key(e.keysym, d, (e.keycode, e.time)))
        root.bind_class(tag, "<Button%s>" % event,
                        lambda e, d=down: monitor.mouse(e.num, d))
    if mouse_up:
        def release_left(event):
            monitor.mouse(1, False)
            mouse_up(event)
        root.bind_class(tag, "<ButtonRelease-1>", release_left)
    root.bind_class(tag, "<Motion>", motion)
    root.bind_class(tag, "<FocusOut>", lambda e: monitor.clear() if e.widget == root else None)
    box.bind("<Button-1>", lambda e: box.focus_set())


def input_result(source, down, drive, control, inputs):
    """只读解释本机按键处理结果。板端是否进入运动仍以遥测为准。"""
    if not down:
        return "已收到松开"
    if source == "leg_raise":
        return "↓ 已按下，串口1请求抬腿" if drive else "仅观察"
    if source == "leg_lower":
        return "↑ 已按下，串口1请求收腿" if drive else "仅观察"
    if not drive:
        return "仅观察"
    if inputs.blocked:
        return "同一运动轴按了多个方向，已停止"
    if source in inputs.active_sources:
        return "等待板端自动解锁" if control.pending is not None else (
            "斜向或平移加旋转组合驱动" if len(inputs.active_sources) > 1 else "本机已接受方向")
    if control.last is None or not control.link:
        return "等待双向通信"
    if control.last.profile != DRIVE_PROFILE:
        return "旧版固件仅观察"
    if control.last.state != "A":
        return "等待板端就绪后自动解锁"
    return "本机无可用许可"


def run(root, port, drive, log, events=None, trace=None):
    """在图形界面线程完成收发，窗口卡住时不会有后台线程继续维持给定。"""
    import tkinter as tk
    from tkinter import ttk
    control = Control(drive)

    def write(frame):
        if port is not None:
            try:
                write_traced(port, frame, trace)
            except OSError:
                control.stop()
                control.link = False

    inputs = DriveInputs(control, write)
    input_status = tk.StringVar(root, value="等待方向输入")
    def direction_event(source, down):
        """按原逻辑处理输入，随后记录来源及处理结果，不改动串口协议。"""
        if drive:
            inputs.change(source, down)
        message = input_result(source, down, drive, control, inputs)
        edge = "按下" if down else "松开"
        input_status.set(f"{source.upper()} {edge} · {message}")
        if events is not None:
            state = control.last.state if control.last else ""
            events.write(f"{time.monotonic():.3f},{source},{edge},{state},{control.op},{message}\n")

    root.title("RM2027 重装 · 板1底盘与腿履带联动")
    body = ttk.Frame(root, padding=18)
    body.grid()
    mode = ttk.Label(body, text="等待固件版本", font=("", 15, "bold"))
    mode.grid(row=0, columnspan=6, pady=5)
    status = ttk.Label(body, text="等待板1速度报告…", width=68, anchor="center")
    status.grid(row=1, columnspan=6, pady=8)
    for j, title in enumerate(("轮位", "目标 rpm", "实测 rpm", "指令 raw", "反馈电流 raw", "温度 ℃")):
        ttk.Label(body, text=title).grid(row=2, column=j, padx=14)
    cells = []
    for i, name in enumerate(NAMES):
        ttk.Label(body, text=name).grid(row=i+3, column=0, pady=5)
        row = []
        for j in range(5):
            cell = ttk.Label(body, text="—", width=9, anchor="center", font=("Monospace", 13))
            cell.grid(row=i+3, column=j+1)
            row.append(cell)
        cells.append(row)
    link = ttk.Label(body, text="检查 USART1 双向接线")
    link.grid(row=7, columnspan=6, pady=10)
    fault_label = ttk.Label(body, text="\n", justify="center", foreground="#ab351e")
    fault_label.grid(row=8, columnspan=6, pady=4)
    directions = []
    for j, (name, op) in enumerate((("按住前进", "F"), ("按住后退", "B")), 1):
        button = ttk.Button(body, text=name, state="disabled", takefocus=False)
        button.grid(row=9, column=j+1)
        button.bind("<ButtonPress-1>", lambda event, d=op: direction_event("mouse-" + d, True))
        directions.append(button)

    def stop(event=None):
        """立即发送停止，不等下一份遥测。串口物理断开由板端超时独立处理。"""
        inputs.stop()

    def release(event):
        """只释放鼠标所有权，普通点击不打断键盘驱动。"""
        for source in ("mouse-F", "mouse-B"):
            if source in inputs.held:
                direction_event(source, False)

    def cancel(event):
        """窗口失焦撤销许可，鼠标拖离只撤销鼠标驱动。"""
        if event.type == tk.EventType.FocusOut:
            if event.widget == root:
                if control.op != "P" or control.shift_held:
                    stop()
                # 保留曾经按下的方向，防止切回时的系统自动重复取得新许可。
                # 若已在别处松开，再在面板按下并松开一次即可清除此方向。
        elif inputs.owner in ("mouse-F", "mouse-B"):
            stop()

    def close():
        """窗口关闭时先撤销运动请求。"""
        stop()
        root.destroy()

    ttk.Button(body, text="停止 Esc", command=stop, state="disabled" if port is None else "normal").grid(row=9, column=4, columnspan=2)
    ttk.Label(body, text=("W A S D Q E 与 ↑ 只显示本机输入，可同时按键。" if port is None else
                          "W/S 前后 · A/D 平移 · Q/E 原地旋转 · ↓ 抬腿 · ↑ 收腿 · 行驶中麦轮继续、履带差速 · Esc 急停")).grid(
        row=10, columnspan=6, pady=(12, 0))
    for button in directions:
        button.bind("<Leave>", cancel)
    root.bind("<Escape>", stop)
    root.bind_all("<FocusOut>", cancel)
    root.protocol("WM_DELETE_WINDOW", close)
    buf = bytearray()
    last_time = time.monotonic()
    last_read = last_time
    max_read_gap_us = 0

    def refresh():
        """只处理最新完整行，积压、超时或格式异常时取消解锁，禁止重放历史动作。"""
        nonlocal last_time, last_read, max_read_gap_us
        try:
            buf.extend(port.read(4096))
            read_time = time.monotonic()
            max_read_gap_us = max(max_read_gap_us, round((read_time - last_read) * 1e6))
            last_read = read_time
            if time.monotonic() - last_time >= 0.1 or len(buf) > 512:
                if control.op != "P" or control.shift_held:
                    stop()
                control.last = None
                control.link = False
                status.config(text="报告超时 · 已撤销许可，检查板1镜像及串口")
                link.config(text="没有新反馈")
                for button in directions:
                    button.config(state="disabled")
                for row in cells:
                    for cell in row:
                        cell.config(text="—")
                if len(buf) > 512:
                    buf.clear()
            lines, remainder = extract_report_frames(buf)
            if lines:
                buf[:] = remainder
                if len(lines) > 1:
                    stop()
                    control.last = None
                received = time.monotonic()
                sample = Sample.parse(lines[-1])
                last_time = time.monotonic()
                write_traced(port, control.reply(sample), trace, received, sample, len(lines), max_read_gap_us)
                max_read_gap_us = 0
                log.write(sample.csv_row(last_time))
                walk = sample.profile == DRIVE_PROFILE
                detail = "按住持续驱动 · 松键减速 · 未测功率" if walk else "旧版固件仅观察"
                mode.config(text=("持续驱动" if drive and walk else "仅观察") + " · " + sample.profile + " · " + detail)
                fault_label.config(text=sample.fault_text() + "\n" + sample.leg_text())
                status.config(text=f"{STATES[sample.state]} · {REASONS[sample.reason]} · 待确认零帧 {sample.zeros}")
                for i, values in enumerate(sample.wheels):
                    for cell, value in zip(cells[i], (*values, "—", "—")):
                        cell.config(text=str(value) if sample.fresh & (1 << i) else "—")
                connected = "双向正常" if control.link else "等待板端回包计数增加"
                if len(lines) > 1:
                    connected = "报告积压，已停止"
                link.config(text=f"{connected} · 回包 {sample.replies} · 反馈 0x{sample.fresh:X}")
                for button in directions:
                    button.config(state="normal" if drive and walk and control.link and sample.fresh == 15 else "disabled")
        except ValueError:
            stop()
            control.last = None
            control.link = False
            status.config(text="报告格式异常，已停止")
        except OSError:
            stop()
            status.config(text="串口或日志中断 · 请检查车辆并重新连接")
            return
        root.after(5, refresh)

    ttk.Label(body, textvariable=input_status).grid(row=12, columnspan=6)
    attach_input_monitor(root, body, direction_event, release)
    if port is None:
        mode.config(text="离线键鼠检查")
        status.config(text="按住时亮绿，松开时熄灭。可以同时按多个键。")
        link.config(text="未连接串口 · 不发送指令")
        body.focus_set()
    else:
        refresh()
    root.mainloop()


def main():
    """要求显式指定串口，默认只能看反馈和验证双向通信。"""
    import tkinter as tk
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="DAP 虚拟串口，例如 /dev/ttyACM0")
    parser.add_argument("--drive", action="store_true", help="允许方向键直接自动解锁并持续驱动")
    parser.add_argument("--input-test", action="store_true", help="只检查本机键鼠，无需串口")
    args = parser.parse_args()
    if args.input_test:
        if args.port or args.drive:
            parser.error("--input-test 不能与串口或 --drive 同用")
        try:
            run(tk.Tk(), None, False, None)
        except tk.TclError as error:
            parser.exit(1, f"无法打开图形面板，{error}\n")
        return
    if not args.port:
        parser.error("请指定串口，或用 --input-test 离线检查键鼠")
    import serial
    directory = Path(__file__).resolve().parents[3] / "build"
    directory.mkdir(exist_ok=True)
    path = directory / f"chassis-{time.time_ns()}.csv"
    try:
        root = tk.Tk()
        with serial.Serial(args.port, 115200, timeout=0, write_timeout=0.02, exclusive=True) as port, \
                path.open("x", encoding="utf-8", buffering=1) as log, \
                path.with_name(path.name.replace("chassis-", "inputs-", 1)).open("x", encoding="utf-8", buffering=1) as events, \
                path.with_name(path.name.replace("chassis-", "link-", 1)).open("x", encoding="utf-8") as trace:
            trace.write(LINK_HEADER)
            events.write("host_s,source,edge,board_state,host_op,result\n")
            log.write(CSV_HEADER)
            print("本次日志", path)
            run(root, port, args.drive, log, events, trace)
    except (OSError, tk.TclError) as error:
        parser.exit(1, f"无法打开面板或串口，{error}\n")


if __name__ == "__main__":
    main()
