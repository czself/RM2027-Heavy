"""把本次回归的断言事件与可选的 CAN、热模型轨迹绘成无需联网的图表。"""
from html import escape
from pathlib import Path
import json

NAMES = {"Can_Bus": "CAN 收发与恢复", "Chassis_Readonly": "四轮反馈联检", "Chassis_Speed": "四轮速度闭环点动", "Dual_Board": "双板通信", "Imu_Heater": "IMU 恒温控制",
         "Imu_Readonly": "IMU 身份与测温", "Wheel_kinematics": "麦轮运动解算", "Remote_Control": "UART5 遥控接收"}

STYLE = """<style>.charts{font:16px/1.55 system-ui,sans-serif;color:#16353f;max-width:1020px;margin:auto}.charts *{box-sizing:border-box}.charts .panel{padding:clamp(14px,3vw,30px);margin:14px 0;border-radius:18px;background:white;border:1px solid #d5e3e5}.charts h2{margin:0 0 4px;font-size:23px}.charts h3{margin:16px 0 6px;font-size:17px}.charts p{margin:6px 0 14px;color:#435966}.charts .barrow{display:grid;grid-template-columns:minmax(8em,1fr) 3fr minmax(6em,1fr);align-items:center;gap:10px;padding:7px 0;color:inherit;text-decoration:none}.charts .barrow:hover .label{text-decoration:underline}.charts .rail{display:flex;height:16px;background:#eaf1f1;border-radius:5px;overflow:hidden}.charts .good{background:#147a68}.charts .bad{background:#b52944}.charts .empty{background:#a1acb0}.charts .grid{display:flex;flex-wrap:wrap;gap:6px}.charts .dot{min-width:36px;display:inline-block;text-align:center;padding:6px;color:white;font-weight:700;border-radius:5px}.charts details{margin-top:8px}.charts summary{cursor:pointer}.charts svg{width:100%;height:auto;display:block;font:13px system-ui;color:#344a52}.charts .num{font-variant-numeric:tabular-nums;font-size:14px}.charts .axis{stroke:#bfcfd2;stroke-dasharray:4 5}.charts .key{color:#106f61;font-weight:650}.charts .failed{color:#a51d3a}.charts table{width:100%;border-collapse:collapse}.charts td,.charts th{border-bottom:1px solid #e0e9eb;text-align:left;padding:5px}@media(max-width:620px){.charts .barrow{grid-template-columns:1fr 1fr}.charts .rail{grid-row:auto;grid-column:1/-1;order:3}.charts .num{text-align:right}.charts .panel{padding:13px}.charts table{font-size:13px}}</style>"""


def line_chart(rows, column, title, limits, ticks, color, step=False):
    """使用模拟时标作横轴，不跨缺失测温连线；占空比在两次采样之间保持。"""
    L, R, T, B = 48, 741, 17, 125
    last = float(rows[-1]["s"])
    lo, hi = limits
    x = lambda t: L + (R-L)*t/last
    y = lambda v: B - (B-T)*(v-lo)/(hi-lo)
    parts = [f'<h3>{title}</h3><svg viewBox="0 0 760 153" role="img"><title>{title}</title>']
    for val in ticks:
        parts.append(f'<path class="axis" d="M{L} {y(val):.2f}H{R}"/><text x="4" y="{y(val)+4:.2f}">{val:g}</text>')
    for t in (0, last/2, last):
        parts.append(f'<text x="{x(t):.2f}" y="148" text-anchor="middle">{t:g} s</text>')
    path, marks, fresh = [], [], True
    for row in rows:
        if not row[column]:
            fresh = True
            continue
        t = float(row["s"])
        v = float(row[column]) / (100 if column == "ticks" else 1)
        xx, yy = x(t), y(v)
        path.append(f'M{xx:.2f} {yy:.2f}' if fresh else f'H{xx:.2f}V{yy:.2f}' if step else f'L{xx:.2f} {yy:.2f}')
        fresh = False
        if len(rows) < 20:
            marks.append(f'<circle cx="{xx:.2f}" cy="{yy:.2f}" r="3" fill="{color}"><title>{t:g} s · {v:.3f}</title></circle>')
    return ''.join(parts)+f'<path d="{" ".join(path)}" fill="none" stroke="{color}" stroke-width="2.5"/>'+''.join(marks)+'</svg>'


def replay(results, trace, can_traces=None, speed_trace=None):
    """将真实采样和任意模块的已执行步骤转换为统一的回放格式。"""
    scenes = []
    for mode, name in (("heat", "IMU · 正常升温"), ("fault", "IMU · 失效关断与超温锁定")):
        frames = [dict(x=float(r["s"]), label=r["event"], status="sample",
                       values=[float(r["sample_c"]) if r["sample_c"] else None,
                               int(r["ticks"])/100]) for r in trace if r["scene"] == mode]
        if frames:
            scenes.append(dict(name=name, unit="s", frames=frames,
                               series=[dict(name="温度", unit="°C"),
                                       dict(name="加热占空比", unit="%", step=True)]))
    for role, rows in (can_traces or {}).items():
        for mode, name, unit, labels, value_unit in (
            ("queue", "CAN1 队列溢出与恢复", "步", ("队列深度", "累计丢帧"), "帧"),
            ("link", "CAN3 断线与重连", "µs", ("对端在线", "双向会话有效"), ""),
        ):
            frames = [dict(x=int(r["x"]), label=r["event"], status="sample",
                           values=[int(r["a"]), int(r["b"])]) for r in rows if r["scene"] == mode]
            if frames:
                scenes.append(dict(name=f"板{role} · {name}", unit=unit, frames=frames,
                                   series=[dict(name=label, unit=value_unit, step=True) for label in labels]))
    speed_rows = speed_trace or []
    if speed_rows:
        wheel_names = ("RF", "LF", "LR", "RR")
        series = [dict(name=f"{wheel} 目标", unit="rpm") for wheel in wheel_names]
        series += [dict(name=f"{wheel} 实测", unit="rpm") for wheel in wheel_names]
        frames = []
        for row in speed_rows:
            values = [float(row[f"{wheel}_target"]) for wheel in wheel_names]
            values += [float(row[f"{wheel}_rpm"]) for wheel in wheel_names]
            frames.append(dict(x=int(row["ms"]), label=row["event"], status="sample", values=values))
        scenes.append(dict(name="板1 · 四轮速度闭环与停止过程", unit="ms", series=series, frames=frames))
    for r in results:
        frames = [dict(x=i, label=g["title"], values=[],
                       status="fail" if any(a[0]=="FAIL" for a in g["rows"]) else
                       "pass" if g["rows"] else "none") for i,g in enumerate(r[1],1)]
        frames.append(dict(x=len(frames)+1, label="脚本结束，退出码 "+str(r[5]), values=[],
                           status="pass" if r[-1] else "fail"))
        scenes.append(dict(name=NAMES.get(r[0],r[0])+" · 测试步骤", unit="步", series=[], frames=frames))
    payload = json.dumps(dict(version=1, scenes=scenes), ensure_ascii=False, separators=(",",":"))
    return (Path(__file__).resolve().parents[1] / "regression_player.html").read_text(encoding="utf-8").replace(
        "__REPLAY_JSON__", payload.replace("<", "\\u003c"))


def figures(results, trace, can_traces=None, speed_trace=None):
    """生成模块断言柱状图、按执行顺序的步骤状态图和模拟物理量曲线。"""
    peak = max([r[3]+r[4] for r in results]+[1])
    out = [STYLE,replay(results, trace, can_traces, speed_trace),'<section class="charts"><div class="panel"><h2>模块检查结果</h2><p>柱长表示执行的断言次数，循环内的重复检查也计入。绿色为通过，红色为失败。点击模块可查看步骤。</p>']
    for i,(name, groups, log, passed, failed, code, elapsed, ok) in enumerate(results):
        status = "通过" if ok else "失败"
        out.append(f'<a class="barrow" href="#flow-{i}"><b class="label">{escape(NAMES.get(name,name))}</b><span class="rail"><i class="good" style="width:{100*passed/peak:.4f}%"></i><i class="bad" style="width:{100*failed/peak:.4f}%"></i></span><span class="num {"failed" if not ok else ""}">{status} · {passed+failed} 次</span></a>')
    out.append('</div>')
    if trace:
        out.append('<div class="panel"><h2>IMU 恒温仿真</h2><p>本机 C 控制器的实际输出。升温场景从 25 °C 开始，每 1.5 秒推进一次热模型，目标 40 °C。板卡未通电参与测试。</p>')
        for scene,title in [('heat','正常升温'),('fault','掉线、恢复与超温')]:
            rows=[r for r in trace if r['scene']==scene]
            if not rows: continue
            out.append(f'<details {"open" if scene=="heat" else ""}><summary><b>{title}</b></summary>')
            out.append(line_chart(rows,'sample_c','传感器输入（°C）',(22,46),[25,30,35,40,45],'#147a68'))
            out.append(line_chart(rows,'ticks','建议加热占空比（%）',(-0.2,5.25),[0,2.5,5],'#a45511',True))
            if scene=='fault':
                out.append('<table><tr><th>时刻</th><th>注入事件</th><th>控制输出</th></tr>')
                for r in rows: out.append(f'<tr><td>{float(r["s"]):g} s</td><td>{escape(r["event"])}</td><td>{int(r["ticks"])/100:.2f}%</td></tr>')
                out.append('</table>')
            out.append('</details>')
        out.append('</div>')
    if speed_trace:
        out.append('<div class="panel"><h2>板1四轮速度闭环仿真</h2><p>目标与反馈来自正式 C 控制器的主机仿真。按播放逐帧查看低速前进、到时停止和四轮转速变化。电流指令写入同次回归 CSV，图表未模拟真实车辆负载。</p><table><tr><th>时刻</th><th>事件</th><th>RF 指令</th><th>LF 指令</th><th>LR 指令</th><th>RR 指令</th></tr>')
        for row in speed_trace[::10]:
            out.append(f'<tr><td>{int(row["ms"])} ms</td><td>{escape(row["event"])}</td>' + ''.join(f'<td>{int(row[f"{wheel}_cmd"])}</td>' for wheel in ("RF", "LF", "LR", "RR")) + '</tr>')
        out.append('</table></div>')
    out.append('<div class="panel"><h2>步骤状态图</h2><p>每格是实际执行的一个步骤，数字表示顺序。绿色表示该步骤记录的检查全部通过，红色表示出现失败，灰色表示未记录断言。展开图例可对照场景名称。</p>')
    for i,r in enumerate(results):
        out.append(f'<div id="flow-{i}"><h3>{escape(NAMES.get(r[0],r[0]))}</h3><div class="grid">')
        legend=[]
        for j,g in enumerate(r[1],1):
            title=g['title'].split('　',1)[-1]
            role=g['key'][1]
            if role!='0': title=f'板{role} · {title}'
            bad=any(item[0]=='FAIL' for item in g['rows'])
            state='失败' if bad else '通过' if g['rows'] else '无断言'
            label=f'{title} · {state} · {len(g["rows"])} 次'
            out.append(f'<span class="dot {"bad" if bad else "good" if g["rows"] else "empty"}" title="{escape(label)}" aria-label="{j} {escape(label)}">{j}</span>')
            legend.append(f'<li>{escape(label)}</li>')
        out.append('</div><details><summary>查看步骤图例</summary><ol>'+''.join(legend)+'</ol></details></div>')
    return ''.join(out)+'</div></section>'
