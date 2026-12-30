#!/usr/bin/env python3
"""验证电脑持续驱动面板协议、双向回包确认和失联时的撤销行为。"""
import csv
import io
import importlib.util
import sys
from pathlib import Path

source = Path(__file__).resolve().parents[3] / "Test/Chassis_Speed/Python/panel.py"
spec = importlib.util.spec_from_file_location("chassis_speed_panel", source)
panel = importlib.util.module_from_spec(spec)
spec.loader.exec_module(panel)


def record(kind, message):
    """按统一回归协议记录当前测试函数、源码位置和检查说明。"""
    import inspect
    frame = inspect.currentframe().f_back
    if frame.f_code.co_name == "check":
        frame = frame.f_back
    print(f"RMTEST\t{kind}\ttest_panel.py\t{frame.f_lineno}\t0\t{frame.f_code.co_name}\t{message}", flush=True)


def check(condition, message):
    """记录一次面板协议判断，失败时终止本模块。"""
    record("PASS" if condition else "FAIL", message)
    if not condition:
        raise AssertionError(message)


def sample(token, replies, state="L", ready=True, fresh=15, zeros=0):
    """创建板端完整 20 字段报告，轮速状态仅用于面板握手测试。"""
    return panel.Sample(token, replies, state, "none", ready, fresh, zeros,
                        [(0, 0, 0)] * 4)


def test_report_framing():
    """验证换行被CDC合并时仍能按连续SPEED标记恢复报告。"""
    first = b"SPEED5,1,0,L,none,1,15,0,0,0,0,0,0,0,0,0,0,0,0,0,0"
    second = first.replace(b",1,0,", b",2,1,")
    frames, remainder = panel.extract_report_frames(first + second)
    check(frames == [first] and remainder == second, "连续SPEED报告无换行时按标记拆帧")
    frames, remainder = panel.extract_report_frames(first + b"\r\n" + second + b"\r\n")
    check(frames == [first, second] and remainder == b"", "标准CRLF报告按换行拆帧")


def test_inputs():
    """不用显示器，模拟 Tk 空闲回调和窗口收到的键鼠事件。"""
    class IdleQueue:
        def __init__(self):
            self.callbacks = {}
            self.tick = 0

        def after(self, ms, callback):
            assert ms == panel.InputMonitor.KEY_RELEASE_CONFIRM_MS
            self.tick += 1
            self.callbacks[self.tick] = callback
            return self.tick

        def after_cancel(self, timer):
            self.callbacks.pop(timer)

        def flush(self):
            for timer in list(self.callbacks):
                self.callbacks.pop(timer)()

    queue = IdleQueue()
    inputs = panel.InputMonitor(queue, lambda: None)
    check([inputs.keys[k] for k in "wsadqe"] == ["前进", "后退", "左平移", "右平移", "左旋", "右旋"],
          "六个键的面板标签与约定方向一致")
    for key in "WASDQE":
        inputs.key(key, True)
    inputs.key("x", True)
    check(inputs.held == set("wasdqe"), "六键可同时识别，忽略无关按键")
    inputs.key("W", False, (25, 501))
    inputs.key("w", True, (25, 501))
    queue.flush()
    check(inputs.held == set("wasdqe"), "长按产生的成对释放与按下不清除按住状态")
    inputs.key("w", False)
    queue.flush()
    check(inputs.held == set("asdqe"), "单键松开不影响其他按键")
    edges = []
    monitor = panel.InputMonitor(queue, lambda: None, lambda k, d: edges.append((k, d)))
    monitor.key("w", True, (25, 10))
    monitor.key("w", False, (25, 510))
    monitor.key("w", True, (25, 657))
    queue.flush()
    check(edges == [("w", True)] and monitor.held == {"w"},
          "长按重复事件即使时间戳不同也不产生假松键")
    monitor.key("w", False, (25, 700))
    queue.flush()
    check(edges[-1] == ("w", False) and not monitor.held,
          "没有后续重复按下时确认真实松键并停止驱动")
    monitor.key("w", True, (25, 710))
    monitor.key("w", False, (25, 715))
    monitor.key("w", True, (25, 730))
    queue.flush()
    check(edges[-2:] == [("w", False), ("w", True)] and monitor.held == {"w"},
          "确认过真实松键后再次按下会开启新一轮驱动")
    monitor.key("w", False, (25, 740))
    queue.flush()
    check(edges[-1] == ("w", False) and not monitor.held, "独立松开经短定时器送达")
    monitor.key("a", True, (25, 800))
    monitor.key("a", False, (25, 810))
    monitor.key("d", True, (25, 811))
    check(edges[-2:] == [("a", False), ("d", True)] and monitor.held == {"d"},
          "反向平移键紧接切换时先确认旧键释放，再处理新键按下")
    for button in (1, 2, 3, 4):
        inputs.mouse(button, True)
    inputs.mouse(1, False)
    check(inputs.held == set("asdqe") | {2, 3}, "鼠标独立松开，滚轮不被锁存")
    inputs.key("s", False)
    inputs.clear()
    queue.flush()
    check(not inputs.held and not inputs.pending, "失焦清除键鼠状态和未确认的松键")
    inputs.key("s", True)
    check(inputs.held == {"s"}, "切回窗口后可开始新一轮检查")
    leg_edges = []
    leg = panel.InputMonitor(queue, lambda: None, lambda key, down: leg_edges.append((key, down)))
    check(leg.keys["up"] == "收腿" and leg.keys["down"] == "抬腿32°",
          "上箭头收腿、下箭头抬腿32度")
    leg.key("Up", True)
    leg.key("Up", True)
    leg.key("w", True)
    check(leg.held == {"up", "w"} and leg_edges == [("leg_lower", True), ("w", True)],
          "上箭头只产生一次收腿边沿，并可与前进同时按住")
    leg.key("Up", False)
    leg.key("Up", True)
    queue.flush()
    check(leg.held == {"up", "w"} and leg_edges == [("leg_lower", True), ("w", True)],
          "系统30毫秒松开/重按重复事件不会切断收腿请求")
    leg.key("Up", False)
    queue.flush()
    check(leg.held == {"w"} and leg_edges[-1] == ("leg_lower", False),
          "真实松开上箭头确认后结束收腿请求，前进键继续保持")


def test_drive_keys():
    """验证六方向、按键自动解锁、松键制动和输入冲突。"""
    for profile, enabled in (("SPEED1", ""), ("SPEED2", ""), ("SPEED3", ""), ("SPEED4", ""), ("SPEED5", "wsadqe")):
        for key, direction in zip("wsadqe", "FBJK__"):
            if key in "qe":
                direction = {"q": "Q", "e": "E"}[key]
            c = panel.Control(True)
            tx = []
            inputs = panel.DriveInputs(c, tx.append)
            def report(i, state):
                row = sample(i, i, state, state == "L")
                row.profile = profile
                return c.reply(row)
            report(1, "L")
            report(2, "L")
            inputs.change(key, True)
            result = panel.input_result(key, True, True, c, inputs)
            expected = "等待板端自动解锁" if key in enabled else "旧版固件仅观察"
            check(result == expected, "输入提示区分自动解锁和固件版本限制")
            if key not in enabled:
                check(c.op == "P" and inputs.owner is None, "本固件不支持的方向没有运动输出")
                check(report(3, "A") == panel.packet("P", 3), "旧版即使已解锁也只收到停止保持")
                continue
            check(c.pending == direction and c.op == "A", "方向键直接启动自动解锁握手")
            check(report(3, "L") == panel.packet("V", 3), "自动解锁使用固件对应的许可命令")
            check(report(4, "A") == panel.packet(direction, 4), "板端确认解锁后立即提交所按方向")
            check(report(5, direction) == panel.packet(direction, 5), "按住时按报告序号持续续期方向")
            inputs.change("mouse-F", False)
            check(c.op == direction and not tx, "普通鼠标松开不影响键盘持有的方向")
            inputs.change(key, False)
            check(tx == [panel.packet("R", 5)] and c.op == "D", "释放持有方向立即请求减速")
            report(6, "L")
            report(7, "L")
            inputs.change(key, True)
            report(8, "L")
            report(9, "A")
            if key in "qe":
                inputs.change("mouse-F", True)
                check(c.op in ("1", "2", "3", "4") and not inputs.blocked,
                      "前后与旋转方向允许组合驱动")
            else:
                conflict_source = {"w": "s", "s": "w", "a": "d", "d": "a"}[key]
                inputs.change(conflict_source, True)
                check(c.op == "P" and inputs.blocked and (not tx or tx[-1] == panel.packet("X")),
                      "相反平移按键保持停止且屏蔽当前按住组合")
                inputs.change(conflict_source, False)
            if key in "qe":
                inputs.change("mouse-F", False)
            report(10, "L")
            check(c.op == "P", "冲突后仍按住的键不能自动重启")

    c = panel.Control(True)
    tx = []
    inputs = panel.DriveInputs(c, tx.append)
    def ready_report(i, state="L"):
        row = sample(i, i, state, state == "L")
        row.profile = "SPEED5"
        return c.reply(row)
    ready_report(1)
    ready_report(2)
    inputs.change("q", True)
    check(ready_report(3) == panel.packet("V", 3), "Q 首次按下自动解锁")
    inputs.change("q", False)
    check(tx == [panel.packet("X")] and c.pending is None, "板端确认前松开会取消待启动方向")
    check(ready_report(4) == panel.packet("P", 4), "取消后不会在解锁状态自动补发方向")
    ready_report(5, "A")
    inputs.change("e", True)
    check(c.op == "E", "板端已处于解锁等待时按 E 直接开始右旋")

    c = panel.Control(True)
    tx = []
    inputs = panel.DriveInputs(c, tx.append)
    def combined_report(i, state="L"):
        row = sample(i, i, state, state == "L")
        row.profile = "SPEED5"
        return c.reply(row)
    combined_report(1)
    combined_report(2)
    inputs.change("w", True)
    inputs.change("q", True)
    check(c.pending == "1" and not inputs.blocked, "W 与 Q 同时按下合成为前进左旋")
    check(combined_report(3) == panel.packet("V", 3), "组合方向通过同一自动解锁握手")
    check(combined_report(4, "A") == panel.packet("1", 4), "板端解锁后收到组合操作码")
    combined_report(5, "1")
    inputs.change("q", False)
    check(c.op == "F" and not tx, "松开 Q 后保持 W 前进，不停车")
    check(combined_report(6, "1") == panel.packet("F", 6), "组合转单轴期间保持方向直到板端确认切换")
    combined_report(7, "F")
    inputs.change("w", False)
    check(tx == [panel.packet("R", 7)], "最后一个运动键松开后请求停车")

    inputs.change("w", True)
    inputs.change("s", True)
    check(inputs.blocked and c.op == "P", "同一平移轴的相反按键仍触发停止")


def test_reply_count_jitter():
    """重复回包计数容忍 UART 处理延迟，计数超时后仍撤销驱动。"""
    c = panel.Control(True)

    def report(token, replies, state="L"):
        row = sample(token, replies, state, state == "L")
        row.profile = "SPEED5"
        return c.reply(row)

    report(20_000, 0)
    report(40_000, 1)
    c.press("F")
    check(report(60_000, 1) == panel.packet("V", 60_000), "已确认链路后进入自动解锁")
    check(report(80_000, 2, "A") == panel.packet("F", 80_000), "解锁后提交前进操作")
    check(report(100_000, 2, "F") == panel.packet("F", 100_000) and c.link,
          "回包计数暂时重复时继续续发当前方向")
    check(report(200_001, 2, "F") == panel.packet("P", 200_001) and not c.link,
          "回包计数超过 100 ms 未推进时撤销驱动")


def main():
    """交叉验证 CRC、报告解析、持续按住运动、松键和每报告确认。"""
    record("STEP", "本机键鼠输入显示")
    test_report_framing()
    test_inputs()
    test_drive_keys()
    test_reply_count_jitter()
    test_diagonal_keys()
    record("STEP", "电脑报告与 CRC 协议")
    check(panel.packet("A", 0x12345678) == bytes.fromhex("a84112345678ed6f"),
          "操作、报告序号大端编码和 CRC16 与板端样例一致")
    fields = ["SPEED1", "123", "4", "L", "none", "1", "15", "0"] + ["0", "0", "0"] * 4
    check(panel.Sample.parse((",".join(fields) + "\r\n").encode("ascii")).ready,
          "20 字段完整报告可以解析")
    try:
        panel.Sample.parse(b"SPEED1,short\n")
        valid = False
    except (ValueError, IndexError):
        valid = True
    check(valid, "截断或字段数错误的报告被拒绝")

    legacy = panel.Sample.parse(",".join(fields).encode())
    row = next(csv.DictReader([panel.CSV_HEADER, legacy.csv_row(0)]))
    check(row["RR_current"] == row["fault_id"] == "" and row["RR_cmd"] == "0",
          "旧版缺失字段留空，仍保留原始零指令")
    combined_fields = ["SPEED5", "124", "9", "1", "none", "0", "15", "0"] + ["0"] * 26
    check(panel.Sample.parse((",".join(combined_fields) + "\n").encode()).state == "1",
          "SPEED5 能解析前进加左旋组合状态")
    diagnostic_fields = combined_fields + ["6", "0", "3", "1", "1", "400", "410", "1250", "1300", "3", "1", "1"]
    diagnostic = panel.Sample.parse((",".join(diagnostic_fields) + "\n").encode())
    diagnostic_row = next(csv.DictReader([panel.CSV_HEADER, diagnostic.csv_row(0)]))
    check(diagnostic.leg_diagnostics[:5] == (6, 0, 3, 1, 1) and "HOLD/NONE" in diagnostic.leg_text()
          and diagnostic_row["legL_x_mrad"] == "400" and diagnostic_row["trackR_status"] == "1",
          "腿状态、故障、位置、力矩和履带反馈可解析并写入 CSV")
    if len(sys.argv) > 1:
        record("STEP", "交叉检查板端生成的回包锁定与单轮停机报告")
        released, late, first, padded = Path(sys.argv[1]).read_bytes().splitlines(keepends=True)
        mismatch = panel.Sample.parse(late)
        check(mismatch.token == 29226138 and mismatch.sequence == (29144145, 29165144, 0, 2000, "Q", "Q", 22999),
              "重复消费旧报告序号被拒，快照保留已消费状态")
        check("22.999 ms" in mismatch.fault_text() and "2.000 ms" in mismatch.fault_text(),
              "面板区分回包所指报告和本轮报告的年龄")
        used = panel.Sample.parse(released)
        row = next(csv.DictReader([panel.CSV_HEADER, used.csv_row(0)]))
        check(row["seq_op"] == "P" and row["seq_prev_op"] == "F" and row["seq_available"] == "0"
              and row["seq_reply_age_us"] == "2000" and row["fault_id"] == "",
              "普通重复回包诊断字段与单轮故障快照分开")
        legacy = b",".join(late.split(b",")[:34])
        check(not panel.Sample.parse(legacy).sequence, "保留 34 字段旧版序号故障报告")
        wrapped = panel.Sample.parse(legacy + b",4294937296,10000,1,1000,81,0")
        check(wrapped.sequence[-1] == 41000, "微秒序号跨 32 位回绕仍可计算年龄")
        for bad in (late.rsplit(b",", 1)[0], late.replace(b",L,", b",Q,"),
                    late.replace(b"seq_used", b"stop"), late.replace(b",0,2000,", b",2,2000,")):
            try:
                panel.Sample.parse(bad)
            except ValueError:
                check(True, "拒绝截断、状态错误或标志无效的回包快照")
            else:
                check(False, "错误的序号快照被接受")
        stalled = panel.Sample.parse(first)
        check(stalled.profile == "SPEED5" and stalled.csv_row(0).split(",")[1] == "SPEED5",
              "新固件与日志明确标注 SPEED5")
        speed2 = b",".join(first.split(b",")[:34]).replace(b"SPEED5", b"SPEED2")
        check(panel.Sample.parse(speed2).profile == "SPEED2",
              "保留读取旧版 SPEED2 的能力")
        check(stalled.fault[:3] == (4, -330, -3) and "右后 4" in stalled.fault_text(),
              "停机快照定位到右后轮，保留清零前的目标和反馈")
        check(stalled.wheels[3] == (0, 0, 0, 0, 18) and stalled.fault[3] == -7200
              and stalled.fault[4:] == (-487, 18), "实时数据、最近计算指令和反馈电流互相独立")
        for reason in (b"continuity", b"overcurrent"):
            check(panel.Sample.parse(first.replace(b"stall", reason)).fault == stalled.fault,
                  "编码器异常和反馈过流均保留单轮快照")
        check(len(padded) % 64 != 0 and panel.Sample.parse(padded).fault == stalled.fault,
              "报告补空格后仍能正确读取快照")
        row = next(csv.DictReader([panel.CSV_HEADER, stalled.csv_row(0)]))
        check(row["fault_id"] == "4" and row["fault_current"] == "-487"
              and row["RR_current"] == "0" and row["fault_temp"] == "18", "CSV 快照和实时数据正确对齐")
        observe = panel.Control(False)
        check(observe.reply(stalled) == panel.packet("P", stalled.token), "读取停机快照不会触发运动")
        for bad in (first.split(b",4,-330,")[0], first.replace(b",4,-330,", b",5,-330,"),
                    first.replace(b",L,stall,", b",F,stall,")):
            try:
                panel.Sample.parse(bad)
            except ValueError:
                check(True, "拒绝截断快照、无效轮位或错误的运动状态")
            else:
                check(False, "错误的快照被接受")

    record("STEP", "主机串口收发轨迹记录原始帧、报告序号和写入长度")
    port, trace = io.BytesIO(), io.StringIO()
    probe = sample(1234, 9)
    panel.write_traced(port, panel.packet("P", 1234), trace, 5.0, probe, 2, 32197)
    panel.write_traced(port, panel.packet("X"), trace)
    rx, stop = csv.DictReader((panel.LINK_HEADER + trace.getvalue()).splitlines())
    check(rx["max_read_gap_us"] == "32197" and not stop["max_read_gap_us"], "读轮询最大间隔只随报告记录")
    check(port.getvalue() == panel.packet("P", 1234) + panel.packet("X"), "记录时保持串口字节顺序与内容")
    check(rx["rx_token"] == rx["tx_token"] == "1234" and rx["lines"] == "2"
          and rx["replies"] == "9" and rx["bytes_written"] == "8", "回包关联同批报告与发送长度")
    check(stop["op"] == "X" and not stop["rx_token"] and stop["event"] == "input", "异步停止与遥测回包单独标记")

    record("STEP", "电脑回包握手、自动解锁和方向控制")
    control = panel.Control(True)
    check(control.reply(sample(1, 0)) == panel.packet("P", 1), "初次报告只发送停止保持")
    check(control.reply(sample(2, 1)) == panel.packet("P", 2) and control.link,
          "只有回包计数增加后确认双向串口")
    control.press("F")
    check(control.reply(sample(3, 2)) == panel.packet("P", 3), "旧版自动解锁路径已关闭")
    record("STEP", "持续按住和松键减速")
    control = panel.Control(True)
    def walk(token, state="L"):
        """构造连续回包的 SPEED5 报告。"""
        frame = sample(token, token - 1, state, state == "L")
        frame.profile = "SPEED5"
        return frame

    control.reply(walk(1))
    control.reply(walk(2))
    control.press("B")
    check(control.reply(walk(3)) == panel.packet("V", 3), "SPEED5 自动解锁发送板端就绪解锁命令")
    check(control.reply(walk(4, "A")) == panel.packet("B", 4), "后退键等待解锁期间持续保持请求")
    check(control.reply(walk(5, "B")) == panel.packet("B", 5), "按住时持续后退")
    check(control.release() == panel.packet("R", 5), "松开立即请求受控停车")
    check(control.reply(walk(6, "D")) == panel.packet("H", 6), "减速时仅维持通信")
    control.press("F")
    check(control.op == "D" and control.reply(walk(7, "D")) == panel.packet("H", 7),
          "减速时再次按住方向也不能恢复驱动")
    check(control.stop() == panel.packet("X") and control.reply(walk(8, "D")) == panel.packet("P", 8),
          "急停直接清零，不再维持制动")
    check(control.reply(walk(9)) == panel.packet("P", 9), "停车后等待人工重新解锁")
    control.press("F")
    check(control.reply(sample(10, 9)) == panel.packet("P", 10), "报告版本改变时撤销许可")
    control = panel.Control(True)
    control.reply(walk(1))
    control.reply(walk(2))
    leg_only = panel.DriveInputs(control, lambda frame: None)
    leg_only.change("leg_raise", True)
    check(control.reply(walk(3)) == panel.packet("P", 3, leg_action=1),
          "静止时单按下箭头发出抬腿请求")
    leg_only.change("leg_raise", False)
    leg_only.change("leg_lower", True)
    check(control.reply(walk(4)) == panel.packet("P", 4, leg_action=2),
          "静止时单按上箭头发出收腿请求")
    leg_only.change("leg_lower", False)
    leg_only.change("w", True)
    check(control.reply(walk(5)) == panel.packet("V", 5),
          "收腿期间按 W 可正常解锁底盘")
    check(control.reply(walk(6, "A")) == panel.packet("F", 6),
          "收腿期间底盘前进命令正常生效")
    control = panel.Control(True)
    control.reply(walk(1))
    control.reply(walk(2))
    shift_start = panel.DriveInputs(control, lambda frame: None)
    shift_start.change("leg_raise", True)
    shift_start.change("w", True)
    check(control.reply(walk(3)) == panel.packet("V", 3, leg_action=1),
          "下箭头与首次前进同时按下时，解锁帧保留抬腿请求")
    check(control.reply(walk(4, "A")) == panel.packet("F", 4, leg_action=1),
          "解锁后前进和抬腿请求同帧生效")
    control = panel.Control(True)
    control.reply(walk(1))
    control.reply(walk(2))
    control.press("F")
    check(control.reply(walk(3, "A")) == panel.packet("F", 3),
          "先进入前进状态，再按上箭头测试行驶中抬腿")
    shift_inputs = panel.DriveInputs(control, lambda frame: None)
    shift_inputs.change("leg_raise", True)
    check(control.reply(walk(4, "F")) == panel.packet("F", 4, leg_action=1),
          "按住下箭头时 USART1 帧同时带前进操作符和抬腿请求")
    check(control.reply(walk(5, "F")) == panel.packet("F", 5, leg_action=1),
          "下箭头保持期间持续发送抬腿请求和当前前进方向")
    shift_inputs.held.add("w")
    shift_inputs.change("a", True)
    check(control.op == "M" and control.reply(walk(6, "F")) == panel.packet("M", 6, leg_action=1),
          "下箭头按住时仍可切换到左前，操作符和抬腿请求同帧传输")
    shift_inputs.change("leg_raise", False)
    check(control.reply(walk(7, "M")) == panel.packet("M", 7),
          "松开下箭头后恢复左前操作码，板端保持腿部状态")
    print("电脑面板协议检查完成")


def test_diagonal_keys():
    """验证 W+A/D、S+A/D 的斜向编码和板端状态确认。"""
    check(panel.DIAGONAL[("B", "J")] == "O" and panel.DIAGONAL[("B", "K")] == "T",
          "S+A、S+D 分别对应左后和右后斜移")
    c = panel.Control(True)
    sent = []
    inputs = panel.DriveInputs(c, sent.append)

    def reply(token, state, ready=False):
        row = sample(token, token - 1, state, ready)
        row.profile = "SPEED5"
        return c.reply(row)

    reply(1, "L", True)
    reply(2, "L", True)
    inputs.change("w", True)
    check(reply(3, "L", True) == panel.packet("V", 3), "W 先走原有自动解锁握手")
    check(reply(4, "A") == panel.packet("F", 4), "板端确认解锁后启动直行")
    check(reply(5, "F") == panel.packet("F", 5), "直行状态完成回显确认")

    for key, op, state in (("a", "M", "左前斜移"), ("d", "N", "右前斜移")):
        if key == "a":
            inputs.change(key, True)
            check(c.op == op and not inputs.blocked and not sent,
                  "W+A 发送左前斜移 M，不触发冲突停止")
            check(reply(6, op) == panel.packet(op, 6), "板端确认 W+A 左前斜移")
            check(panel.STATES[op] == state, "M 在面板显示左前斜移")
            inputs.change(key, False)
            check(c.op == "F", "松开 A 后保留 W 直行")
            inputs.change("d", True)
            check(c.op == "F" and c.transition_next == "N", "快速改按 D 时先排队直行桥接，再切右前")
            check(reply(7, "M") == panel.packet("F", 7), "左前斜移收到桥接命令")
            check(reply(8, "F") == panel.packet("N", 8), "板端确认直行后再提交右前斜移")
            check(reply(9, "N") == panel.packet("N", 9), "板端确认右前斜移状态")
        else:
            check(c.op == op and not inputs.blocked,
                  "W+D 从直行状态切换为右前斜移 N")
            check(reply(10, op) == panel.packet(op, 10), "板端确认 W+D 右前斜移")
            check(panel.STATES[op] == state, "N 在面板显示右前斜移")
            inputs.change(key, False)
            check(c.op == "F", "松开 D 后保留 W 直行")
    turn = panel.Control(True)
    turn.last = sample(20, 10, "1")
    turn.last.profile = "SPEED5"
    turn.link = True
    turn.op = "1"
    turn_inputs = panel.DriveInputs(turn, lambda frame: None)
    turn_inputs.held.update(("w", "q"))
    turn_inputs.change("q", False)
    turn_inputs.change("e", True)
    check(turn.op == "F" and turn.transition_next == "2",
          "直行加左旋快速切右旋时排队直行桥接")
    def turn_report(token, state):
        row = sample(token, token - 10, state)
        row.profile = "SPEED5"
        return turn.reply(row)
    check(turn_report(21, "1") == panel.packet("F", 21), "从前进左旋状态先发前进桥接")
    check(turn_report(22, "F") == panel.packet("2", 22), "确认前进后再发前进右旋")
    check(turn_report(23, "2") == panel.packet("2", 23), "板端完成左右旋切换")

    reverse = panel.Control(True)
    reverse.last = sample(30, 15, "B")
    reverse.last.profile = "SPEED5"
    reverse.link = True
    reverse.op = "B"
    reverse_inputs = panel.DriveInputs(reverse, lambda frame: None)
    reverse_inputs.held.add("s")
    reverse_inputs.change("e", True)
    check(reverse.op == "4" and not reverse_inputs.blocked,
          "S+E 合成为后退右旋组合操作码 4")

    def reverse_report(token, state):
        row = sample(token, token - 15, state)
        row.profile = "SPEED5"
        return reverse.reply(row)

    check(reverse_report(31, "4") == panel.packet("4", 31), "板端确认后退右旋组合")
    reverse_inputs.change("e", False)
    reverse_inputs.change("q", True)
    check(reverse.op == "B" and reverse.transition_next == "3",
          "后退时右旋切左旋先排队后退桥接")
    check(reverse_report(32, "4") == panel.packet("B", 32), "从后退右旋状态发后退桥接")
    check(reverse_report(33, "B") == panel.packet("3", 33), "确认后退桥接后再发后退左旋")
    check(reverse_report(34, "3") == panel.packet("3", 34), "板端完成后退左右旋切换")
    reverse_inputs.change("q", False)
    reverse_inputs.change("e", True)
    check(reverse.op == "B" and reverse.transition_next == "4",
          "后退时左旋切右旋同样先排队后退桥接")

    for keys, op in ((("w", "a", "q"), "a"), (("w", "d", "q"), "b"),
                     (("s", "a", "q"), "c"), (("s", "d", "q"), "d"),
                     (("w", "a", "e"), "e"), (("w", "d", "e"), "f"),
                     (("s", "a", "e"), "g"), (("s", "d", "e"), "h")):
        full = panel.DriveInputs(panel.Control(True), lambda frame: None)
        full.control.last = sample(40, 20, "A")
        full.control.last.profile = "SPEED5"
        full.control.link = True
        for key in keys:
            full.change(key, True)
        check(full.control.op == op and not full.blocked,
              f"{'+'.join(key.upper() for key in keys)} 三轴组合映射到 {op}")

    switch = panel.Control(True)
    switch.last = sample(50, 25, "F")
    switch.last.profile = "SPEED5"
    switch.link = True
    switch.op = "F"
    switch_inputs = panel.DriveInputs(switch, lambda frame: None)
    switch_inputs.held.add("w")
    switch_inputs.change("w", False)
    switch_inputs.change("s", True)
    check(switch.op == "D" and switch.transition_next == "B",
          "前进切后退保持按键意图，先受控停车")
    def switch_report(token, replies, state, ready=False, zeros=0):
        row = sample(token, replies, state, ready, zeros=zeros)
        row.profile = "SPEED5"
        return row

    check(switch.reply(switch_report(51, 26, "D")) == panel.packet("H", 51),
          "方向反转停车期间维持通信")
    parked = switch_report(52, 27, "L", False, zeros=3)
    check(switch.reply(parked) == panel.packet("P", 52) and switch.transition_next == "B",
          "停车后的零电流确认帧期间保留后退目标但不提前解锁")
    parked = switch_report(53, 28, "L", True)
    check(switch.reply(parked) == panel.packet("V", 53) and switch.pending == "B",
          "停车完成后自动重新解锁并恢复当前按住的后退目标")
    ready = switch_report(54, 29, "A")
    check(switch.reply(ready) == panel.packet("B", 54), "板端解锁后恢复后退命令")

    print("斜向键盘映射检查完成")


if __name__ == "__main__":
    main()
