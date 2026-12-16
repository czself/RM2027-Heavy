#!/usr/bin/env python3
"""Build a standalone eight-motor simulation viewer without third-party packages."""

import csv
import json
import math
import sys
from pathlib import Path


FIELDS = "ms stage id nominal_radps target_radps measured_radps error_rad".split()


def load(path):
    """Group complete, synchronous samples. Keep every point for peak detection."""
    times, stages, axes = [], [], [[] for _ in range(8)]
    with path.open(newline="", encoding="utf-8-sig") as source:
        rows = csv.DictReader(source)
        if rows.fieldnames != FIELDS:
            raise ValueError("CSV 表头应为 " + ",".join(FIELDS))
        for row in rows:
            try:
                ms, motor = int(row["ms"]), int(row["id"])
                values = [float(row[key]) for key in FIELDS[3:]]
            except (TypeError, ValueError) as exc:
                raise ValueError(f"第 {rows.line_num} 行缺少有效数值") from exc
            if not 1 <= motor <= 8 or ms < 0 or not row["stage"] or None in row:
                raise ValueError(f"第 {rows.line_num} 行的 ID、时间、阶段或列数有误")
            values.append(values[1] - values[2])  # speed error after the outer loop
            if not all(map(math.isfinite, values)):
                raise ValueError(f"第 {rows.line_num} 行含无效速度或角度")
            if not times or ms != times[-1]:
                if times and (ms < times[-1] or any(len(a) != len(times) for a in axes)):
                    raise ValueError(f"{times[-1]} ms 的八路样本不齐或时间倒序")
                times.append(ms)
                stages.append(row["stage"])
            axis = axes[motor - 1]
            if len(axis) == len(times) or stages[-1] != row["stage"]:
                raise ValueError(f"{ms} ms 的电机号重复或阶段不一致")
            axis.append(values)
    if not times or any(len(a) != len(times) for a in axes):
        raise ValueError("没有完整的八路仿真记录")
    return {"times": times, "stages": stages, "axes": axes}


PAGE = """<!doctype html>
<html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>重装底盘 · 八电机串级闭环仿真</title>
<style>
* {box-sizing:border-box}
body {margin:0;background:#f1f5f7;color:#18344a;font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
main {max-width:1120px;margin:auto;padding:22px}
header,.legend,.timeline {display:flex;align-items:center;gap:8px 18px;flex-wrap:wrap}
header {justify-content:space-between}
h1,h2,p {margin:0} h1 {font-size:24px} h2 {font-size:16px}
small,p,footer {color:#526878;font-size:13px}
header b {color:#006658;background:#ddf2eb;border-radius:6px;padding:5px 10px;font-size:13px}
nav,#peaks {display:grid;grid-template-columns:repeat(8,1fr);gap:8px;margin-top:14px}
#peaks {grid-template-columns:repeat(3,1fr);margin:10px 0}
button,article {border:1px solid #cfdae2;border-radius:9px;background:white}
button {cursor:pointer;font:inherit;color:inherit;padding:9px}
button:hover {border-color:#007968} button[aria-pressed=true] {background:#00695c;color:white}
button:focus-visible,input:focus-visible {outline:3px solid #f4a13e;outline-offset:2px}
#peaks button {text-align:left;padding:11px 15px}
#peaks strong {display:block;font-size:21px}
article {padding:15px 18px;margin-bottom:10px}
.timeline {border-bottom:1px solid #e0e7ed;padding-bottom:10px}
input {flex:1;min-width:120px;accent-color:#00695c;cursor:pointer}
.legend {margin-top:12px;font-size:13px;gap:3px 16px}
.legend span {font-weight:600} .legend output {display:inline-block;min-width:6em}
.plot {position:relative} canvas {display:block;width:100%;height:119px;cursor:crosshair;touch-action:pan-y}
#c0 {height:168px}
.plot i {position:absolute;top:9px;bottom:23px;width:1px;background:#243d56;pointer-events:none}
@media(max-width:760px) {
 main {padding:12px} h1 {font-size:20px} nav {grid-template-columns:repeat(4,1fr)}
 button {padding:8px 2px;font-size:13px} #peaks button {padding:8px 5px}
 #peaks strong {font-size:16px} article {padding:9px}
 .legend h2 {width:100%} small {font-size:12px} input {flex-basis:100%;order:3}
}
</style></head>
<body><main>
<header><h1>重装底盘 · 八电机串级闭环</h1><b>离线仿真 · 无实车数据</b></header>
<nav aria-label="选择电机" id="motors"></nav>
<section id="peaks" aria-label="点击跳转到绝对值峰值"></section>
<article>
<div class="timeline"><h2 id="motor"></h2><input id="slider" type="range" min="0" aria-label="采样时刻">
<b id="time"></b><span id="stage"></span></div>
<div id="charts"></div>
</article>
<footer>点击峰值查看对应时刻，移动光标或拖动滑块可同步查看三张图。切换电机时保留当前时刻。
速度误差为内环目标减去仿真实际速度。角度误差取位置环内的跟踪偏差，连续转动轴会限幅。
所有读数按减速后输出轴表示，正负沿用各电机原方向。<span id="range"></span></footer>
</main><script>
const {times, stages, axes} = /*DATA*/;
const names = ['右前轮','左前轮','左后轮','右后轮','左履带','右履带','左后腿','右后腿'];
const phase = {locked:'锁停',ready:'待解锁',starting:'等待反馈',drive:'平地移动',manual:'慢动',
 wait:'等待上阶',seek:'接近台阶',lift:'履带抬升',cross:'前轮过沿',settle:'导轮落台',confirm:'等待承重确认',
 retract:'同步收腿',exit:'后轮滚边',level:'上台停车',verify:'等待登顶确认',done:'完成',fault:'故障'};
const labels = ['轨迹名义','内环目标','仿真实际','角度误差','速度误差'];
const colors = ['#647686','#295cb1','#00735f','#994921','#7448a6'];
const series = [[0,1,2],[3],[4]];
const byId = id => document.getElementById(id);
const slider = byId('slider'), last = times.length-1, span = times[last]-times[0] || 1;
const seconds = i => (times[i]/1000).toFixed(3)+' s';
const fmt = n => n === 0 ? '0' : Math.abs(n) < .0001 ? n.toExponential(2) : String(+n.toFixed(5));
const left=62, right=12;
let rows;
slider.max=last;
byId('range').textContent='每台电机共 '+times.length+' 个采样点。';

function seek(i) {
  slider.value=i;
  byId('time').textContent=seconds(i);
  byId('stage').textContent=Object.hasOwn(phase,stages[i]) ? phase[stages[i]] : stages[i];
  rows[i].forEach((v,j) => byId('v'+j).textContent=fmt(v));
  document.querySelectorAll('.plot i').forEach(el => {
    const w=el.parentElement.clientWidth-left-right;
    el.style.left=(left+w*(times[i]-times[0])/span)+'px';
  });
}

function draw() {
  series.forEach((cols,k) => {
    const canvas=byId('c'+k), ctx=canvas.getContext('2d'), scale=window.devicePixelRatio || 1;
    const w=canvas.clientWidth, h=canvas.clientHeight, width=w-left-right;
    canvas.width=w*scale; canvas.height=h*scale; ctx.scale(scale,scale);
    const mid=(h-14)/2, half=mid-10;
    let peak=0;
    for (const row of rows) for (const col of cols) peak=Math.max(peak,Math.abs(row[col]));
    peak=peak || 1;
    ctx.font='11px system-ui'; ctx.fillStyle='#496072'; ctx.textAlign='right';
    for (const sign of [-1,0,1]) {
      const y=mid-half*sign;
      ctx.fillText(fmt(peak*sign),left-7,y+4,left-9);
      ctx.fillStyle=sign ? '#e4ebf0' : '#adbfca'; ctx.fillRect(left,y,width,1);
      ctx.fillStyle='#496072';
    }
    const ticks=last ? Math.min(last,Math.max(1,Math.floor(width/112))) : 0;
    for (let j=0;j<=ticks;j++) {
      const f=j/(ticks||1);
      ctx.textAlign=!j ? 'left' : j===ticks ? 'right' : 'center';
      ctx.fillText(((times[0]+span*f)/1000).toFixed(3)+' s',left+width*f,h-4);
    }
    for (const col of cols) {
      ctx.beginPath(); ctx.strokeStyle=colors[col]; ctx.lineWidth=col===0 ? 3 : 1.7;
      ctx.setLineDash(col===0 ? [5,5] : col===1 ? [9,3] : []);
      rows.forEach((row,i) => ctx.lineTo(left+width*(times[i]-times[0])/span,mid-half*row[col]/peak));
      if (!last) ctx.lineTo(left+3,mid-half*rows[0][col]/peak);
      ctx.stroke();
    }
  });
  seek(+slider.value);
}

function choose(m, initial=false) {
  rows=axes[m];
  byId('motor').textContent=(m+1)+' 号 · '+names[m];
  Array.from(byId('motors').children).forEach((b,i)=>b.setAttribute('aria-pressed',i===m));
  byId('peaks').replaceChildren();
  for (const col of [3,4,2]) {
    let at=0;
    rows.forEach((r,i)=>{if (Math.abs(r[col])>Math.abs(rows[at][col])) at=i});
    const b=document.createElement('button'), unit=col===3 ? 'rad' : 'rad/s';
    const title=col===2 ? '实际速度' : labels[col];
    b.innerHTML='<small>'+title+'绝对峰值</small><strong>'+fmt(Math.abs(rows[at][col]))+
                ' <small>'+unit+'</small></strong><small>定位到 '+seconds(at)+' ↗</small>';
    b.onclick=()=>seek(at);
    byId('peaks').append(b);
    if (initial && col===3) slider.value=at;
  }
  draw();
}

names.forEach((name,i)=>{
  const b=document.createElement('button');
  b.textContent=(i+1)+' '+name; b.onclick=()=>choose(i); byId('motors').append(b);
});
series.forEach((cols,k)=>{
  const title=['输出轴速度 · rad/s','角度误差 · rad','速度误差 · rad/s'][k];
  const legend=cols.map(j=>'<span style="color:'+colors[j]+'">'+(k?'当前':labels[j])+
    ' <output id="v'+j+'"></output></span>').join('');
  byId('charts').insertAdjacentHTML('beforeend','<div class="legend"><h2>'+title+'</h2>'+legend+
    '</div><div class="plot"><canvas id="c'+k+'" aria-label="'+title+'"></canvas><i></i></div>');
  const canvas=byId('c'+k);
  canvas.onpointerdown=canvas.onpointermove=e=>{
    const t=times[0]+span*(e.offsetX-left)/(canvas.clientWidth-left-right);
    let lo=0,hi=last;
    while (lo<hi) {
      const j=(lo+hi)>>1;
      if (times[j]<t) lo=j+1; else hi=j;
    }
    seek(lo && t-times[lo-1]<times[lo]-t ? lo-1 : lo);
  };
});
slider.oninput=()=>seek(+slider.value);
window.addEventListener('resize',draw);
choose(0,true);
</script></body></html>
"""


def main(source, output):
    if output.exists() and source.samefile(output):
        raise ValueError("输入和输出不能是同一文件")
    payload = json.dumps(load(source), separators=(",", ":"), allow_nan=False)
    output.write_text(PAGE.replace("/*DATA*/", payload.replace("<", "\\u003c")), encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("Usage: precision_view.py input.csv output.html")
    try:
        main(Path(sys.argv[1]), Path(sys.argv[2]))
    except (ValueError, OSError, csv.Error) as error:
        raise SystemExit(str(error)) from error
