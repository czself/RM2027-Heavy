"""读取 C 回归实际产生的轨迹，生成无外部依赖的交互报告。"""
import csv
import json
import sys
from pathlib import Path

source, target = map(Path, sys.argv[1:])
with source.open(encoding="utf-8", newline="") as f:
    rows = list(csv.DictReader(f))
data = {}
for mode in ("heat", "fault"):
    data[mode] = [[float(r["s"]), float(r["sample_c"]) if r["sample_c"] else None,
                   int(r["ticks"]), int(r["state"]), r["event"],
                   float(r["model_c"]) if r["model_c"] else None]
                  for r in rows if r["scene"] == mode]
assert len(data["heat"]) == 400 and len(data["fault"]) == 8
page = """<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>板1 IMU 恒温仿真回放</title>
<style>
*{box-sizing:border-box}body{max-width:920px;margin:auto;padding:28px 16px;color:#18303d;background:#f5f8f8;font:16px/1.6 system-ui,sans-serif}h1{font-size:28px;margin:0}h2{font-size:18px;margin:12px 0 0}section{background:white;border:1px solid #cbdadf;border-radius:12px;padding:12px 18px;margin-top:14px}button,select{font:inherit;padding:4px 10px}svg{display:block;width:100%;height:auto}.controls{display:flex;gap:12px;align-items:center;flex-wrap:wrap}input{flex:1;min-width:140px}output{display:block;font-variant-numeric:tabular-nums;font-weight:600}.note{color:#465d67}table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid #dde7e9;padding:5px}@media(max-width:600px){section{padding:10px}table{font-size:13px}}
</style><h1>板1 IMU 恒温仿真回放</h1><p class="note">数据来自本机运行的 C 控制器。温度来自模拟输入，整个过程没有连接板卡。</p>
<label>场景 <select id="scene"><option value="heat">从 25 °C 升到目标 40 °C</option><option value="fault">掉线、恢复、超温和冷却</option></select></label>
<section><div class="controls"><button id="play">播放</button><label for="seek">采样点</label><input id="seek" type="range" min="0" value="0" step="1"></div><output id="readout"></output><div id="note"></div></section>
<section><h2>传感器输入（°C）</h2><svg id="temps" viewBox="0 0 800 160" role="img" aria-label="模拟温度和目标温度"></svg><small>蓝点为模拟传感器读数，虚线为 40 °C 目标。没有新样本的时刻留空。</small>
<h2>控制器建议占空比（%）</h2><svg id="duties" viewBox="0 0 800 130" role="img" aria-label="PWM 占空比随时间变化"></svg><small>500 计数对应 5%，0 计数表示建议关闭加热。横轴为模拟时间（秒）。</small></section>
<section id="detail"></section>
<script>
const data=PAYLOAD, el=id=>document.getElementById(id), states=['等待测温','正常调节','测温失效','超温锁定'];
let timer=null;
function pause(){clearInterval(timer);timer=null;el('play').textContent='播放'}
function chart(id,series,field,lo,hi,i){
 const temp=field===1,H=temp?160:130,L=46,R=785,B=H-24,T=12,max=series[series.length-1][0];
 const x=t=>L+t/max*(R-L),y=v=>B-(v-lo)/(hi-lo)*(B-T),val=r=>temp?r[1]:r[2]/100;
 let svg='',path='',prev=null;
 for(const n of temp?[25,40,45]:[0,2.5,5])svg+='<path d="M'+L+' '+y(n)+' H'+R+'" stroke="'+(n===40?'#65737f':'#d9e3e6')+'" stroke-dasharray="4 4"/><text x="5" y="'+(y(n)+4)+'">'+n+'</text>';
 series.forEach(r=>{let v=val(r);if(v===null){prev=null;return}const a=x(r[0]),b=y(v);
 path+=(prev===null?'M'+a+' '+b:temp?' L'+a+' '+b:' H'+a+' V'+b)+' ';prev=b;
 if(temp)svg+='<circle cx="'+a+'" cy="'+b+'" r="'+(series.length>10?1.4:4)+'" fill="#16749a"/>';});
 svg+='<path d="'+path+'" fill="none" stroke="'+(temp?'#16749a':'#bd610a')+'" stroke-width="2"/>';
 svg+='<path d="M'+x(series[i][0])+' '+T+' V'+B+'" stroke="#40245a" stroke-dasharray="3 3"/>';
 if(val(series[i])!==null)svg+='<circle cx="'+x(series[i][0])+'" cy="'+y(val(series[i]))+'" r="4" fill="#40245a"/>';
 svg+='<text x="'+L+'" y="'+(H-3)+'">0 s</text><text text-anchor="end" x="'+R+'" y="'+(H-3)+'">'+max+' s</text>';el(id).innerHTML=svg;
}
function draw(){const mode=el('scene').value,s=data[mode],i=+el('seek').value,r=s[i];
 el('readout').textContent=r[0].toFixed(3)+' s　｜　'+(r[1]===null?'无新样本':r[1].toFixed(3)+' °C')+'　｜　'+(r[2]/100).toFixed(2)+'%　｜　'+states[r[3]];
 el('note').textContent=r[4]+(r[5]===null?'':'，采样前模型温度 '+r[5].toFixed(3)+' °C');
 chart('temps',s,1,20,47,i);chart('duties',s,2,0,5.4,i);
}
function reset(){pause();const mode=el('scene').value,s=data[mode];el('seek').max=s.length-1;el('seek').value=0;
 el('detail').innerHTML=mode==='heat'?'<b>这条曲线怎么来的？</b><p>程序每次推进 1.5 秒。先按 0.125 °C 分辨率模拟读温，再让 C 控制器算出加热量，最后用热模型算下一拍的温度。假设环境 25 °C、热时间常数 90 秒，持续输出 5% 时稳态温升为 24 °C。真实板卡的升温速度和精度还要实测。</p>':'<b>故障事件明细</b><table><tr><th>时间（s）</th><th>注入事件</th><th>占空比</th><th>状态</th></tr>'+s.map(r=>'<tr><td>'+r[0].toFixed(3)+'</td><td>'+r[4]+'</td><td>'+(r[2]/100).toFixed(2)+'%</td><td>'+states[r[3]]+'</td></tr>').join('')+'</table>';draw()}
el('scene').onchange=reset;el('seek').oninput=()=>{pause();draw()};
el('play').onclick=()=>{if(timer){pause();return}const slider=el('seek');if(+slider.value>=+slider.max)slider.value=0;draw();el('play').textContent='暂停';
 timer=setInterval(()=>{slider.value=+slider.value+1;draw();if(+slider.value>=+slider.max)pause()},el('scene').value==='heat'?65:900)};reset();
</script></html>"""
target.write_text(page.replace("PAYLOAD", json.dumps(data, ensure_ascii=False)), encoding="utf-8")
print(target)
