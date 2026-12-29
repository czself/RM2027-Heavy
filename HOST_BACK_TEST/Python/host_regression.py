#!/usr/bin/env python3
"""发现并运行主机回归脚本，记录实际执行的步骤和断言，生成离线 HTML。"""
import csv
from regression_charts import figures
import argparse
import os
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from html import escape
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
KIND = {"PASS": "通过", "FAIL": "失败"}


def run_module(script, args, artifacts):
    """运行一个模块，按出现顺序记录步骤、断言及编译器输出。"""
    name = script.parent.parent.name
    groups = []
    log = []
    passed = failed = 0
    start = time.monotonic()
    print(f"\n▶ {name}", flush=True)
    env = dict(os.environ, RM_HOST_TRACE="1", RM_HOST_ARTIFACT_DIR=str(artifacts))
    with subprocess.Popen(["bash", str(script)], cwd=ROOT, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, errors="replace") as proc:
        for raw in proc.stdout:
            line = raw.rstrip("\r\n")
            fields = line.split("\t", 6)
            if len(fields) != 7 or fields[0] != "RMTEST" or fields[1] not in ("STEP", "PASS", "FAIL"):
                log.append(line)
                print("  " + line, flush=True)
                continue
            _, kind, file, lineno, role, function, message = fields
            key = file, role
            if kind == "STEP" or not groups or groups[-1]["key"] != key:
                title = message if kind == "STEP" else "初始检查"
                location = file + (f" · 板{role}" if role != "0" else "")
                print(f"  {location}　{title}", flush=True)
                groups.append(dict(key=key, title=f"{location}　{title}", rows=[]))
            if kind != "STEP":
                passed += kind == "PASS"
                failed += kind == "FAIL"
                record = (kind, f"{file}:{lineno}　{function}", message)
                groups[-1]["rows"].append(record)
                if args.live or kind == "FAIL":
                    print(f"    {KIND[kind]}　{record[1]}　{message}", flush=True)
        code = proc.wait()
    elapsed = time.monotonic() - start
    ok = code == 0 and failed == 0
    print(f"  {'通过' if ok else '失败'}　断言通过 {passed} 次，失败 {failed} 次，脚本退出码 {code}，耗时 {elapsed:.2f} s")
    return name, groups, log, passed, failed, code, elapsed, ok


def build_report(results, trace, can_traces=None, speed_trace=None):
    """生成自包含 HTML，重复条件按连续出现次数折叠，失败自动展开。"""
    all_pass = all(r[-1] for r in results)
    total = sum(r[3] + r[4] for r in results)
    parts = ['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>主机回归测试过程</title>',
             '<style>body{max-width:1050px;margin:32px auto;padding:0 16px;background:#f6f8fa;color:#193649;font:16px/1.6 system-ui}h1{margin-bottom:4px}article{background:white;border:1px solid #cad9df;border-radius:10px;padding:12px 18px;margin:14px 0}summary{cursor:pointer;padding:4px}table{border-collapse:collapse;width:100%;font-size:14px}td,th{border-bottom:1px solid #dde6ea;padding:4px;text-align:left}code,pre{white-space:pre-wrap;overflow-wrap:anywhere}.fail{color:#a22020;font-weight:bold}.pass{color:#07664c}button{padding:6px 12px;margin-right:8px}</style>',
             '<h1>主机回归测试过程</h1>',
             f'<p>{datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S %z")} · {len(results)} 个模块 · {total} 次断言 · {"全部通过" if all_pass else "存在失败"}</p>',
             figures(results, trace, can_traces, speed_trace),
             '<p>展开模块和步骤，即可查看实际执行的条件及源码位置。循环内同一条件连续执行时显示次数。退出码非零的模块会标红。测试均在电脑运行。</p>',
             '<button onclick="document.querySelectorAll(\'details\').forEach(d=>d.open=true)">全部展开</button><button onclick="document.querySelectorAll(\'details\').forEach(d=>d.open=false)">全部收起</button>']
    for name, groups, log, passed, failed, code, elapsed, ok in results:
        parts.append(f'<article><details {"open" if not ok else ""}><summary><b>{escape(name)}</b> · <span class="{"pass" if ok else "fail"}">{"通过" if ok else "失败"}</span> · {passed + failed} 次断言 · {elapsed:.2f} s</summary>')
        for group in groups:
            rows = group["rows"]
            bad = any(row[0] == "FAIL" for row in rows)
            parts.append(f'<details {"open" if bad else ""}><summary class="{"fail" if bad else ""}">{escape(group["title"])} · {len(rows)} 次检查</summary><table><tr><th>结果</th><th>源码位置与函数</th><th>执行条件</th></tr>')
            from itertools import groupby
            for (kind, location, msg), repeat in groupby(rows):
                n = sum(1 for _ in repeat)
                parts.append(f'<tr><td class="{kind.lower()}">{KIND[kind]}{f" × {n}" if n > 1 else ""}</td><td>{escape(location)}</td><td><code>{escape(msg)}</code></td></tr>')
            parts.append('</table></details>')
        if not groups:
            parts.append('<p>没有收到结构化检查记录。请查看脚本输出及退出码。</p>')
        parts.append(f'<p>脚本退出码 {code}</p><pre>{escape(chr(10).join(log))}</pre></details></article>')
    return ''.join(parts) + '</html>'


def main():
    """发现模块、逐个运行并原子更新报告，只要有失败就返回非零。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="实时打印每一次断言（默认实时打印中文步骤）")
    parser.add_argument("--report", type=Path, default=ROOT/"build"/"主机回归测试过程.html", help="离线报告输出路径")
    parser.add_argument("--site", type=Path, help="额外导出只含公开图表的静态栏目首页")
    args = parser.parse_args()
    scripts = sorted((ROOT/"HOST_BACK_TEST").glob("*/Python/run_host_tests.sh"))
    if not scripts:
        print("未发现主机测试模块", file=sys.stderr)
        return 1
    with tempfile.TemporaryDirectory() as work:
        results = [run_module(s, args, Path(work)) for s in scripts]
        trace = []
        source = Path(work)/"imu-heater.csv"
        if source.exists() and any(r[0] == "Imu_Heater" and r[-1] for r in results):
            with source.open(encoding="utf-8", newline="") as f:
                trace = list(csv.DictReader(f))
        can_traces = {}
        speed_trace = []
        speed_source = Path(work)/"chassis-speed.csv"
        if speed_source.exists() and any(r[0] == "Chassis_Speed" and r[-1] for r in results):
            with speed_source.open(encoding="utf-8", newline="") as f:
                speed_trace = list(csv.DictReader(f))
        if any(r[0] == "Can_Bus" and r[-1] for r in results):
            for role in (1, 2):
                with (Path(work)/f"can{role}.csv").open(encoding="utf-8", newline="") as f:
                    can_traces[role] = list(csv.DictReader(f))
    dst = args.report.expanduser().resolve()
    dst.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=dst.parent, delete=False) as out:
        out.write(build_report(results, trace, can_traces, speed_trace))
    os.replace(out.name, dst)
    if args.site:
        site = args.site.expanduser()
        site.parent.mkdir(parents=True, exist_ok=True)
        count = sum(r[-1] for r in results)
        header = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
                  '<title>主机回归测试 · HERO之家</title><style>body{background:#f2f6f7;margin:0;padding:20px max(14px,calc((100vw - 1020px)/2));font:16px/1.6 system-ui;color:#193845}nav a{color:#116957}header{padding:24px 0 8px}h1{font-size:clamp(29px,5vw,48px);margin:4px 0}</style>'
                  '<nav aria-label="栏目导航"><a href="../">HERO之家 · 首页</a></nav><header><small>RM2027 HEAVY / HOST TESTS</small><h1>主机回归测试</h1>'
                  f'<p>本次通过 {count} / {len(results)} 个模块 · {sum(r[3]+r[4] for r in results)} 次断言</p>'
                  f'<small>测试快照生成于 {datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S %z")}。结果来自电脑仿真，不代表实板验收。</small></header>')
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=site.parent, delete=False) as out:
            out.write(header + figures(results, trace, can_traces, speed_trace) + '</html>')
        os.chmod(out.name, 0o644)
        os.replace(out.name, site)
        print(f"网站图表　{site}")
    print(f"\n过程报告　{dst}")
    return int(any(not r[-1] for r in results))


if __name__ == "__main__":
    sys.exit(main())
