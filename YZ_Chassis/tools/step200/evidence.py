"""将 12 月 17 日的原始记录复核为测试包摘要。不会生成或修改标定。"""
import csv
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess
import sys

TOOLS = Path(__file__).resolve().parents[1]


def require(value, what):
    if not value:
        raise ValueError(what)


def raw(path):
    return path.read_bytes()


def doc(path):
    return json.loads(path.read_text())


def readback(p):
    require(raw(p/'ram.bin') == raw(p/'readback.bin'), f"SRAM 回读不符 {p.name}")


def checked(kind, p):
    readback(p)
    result = subprocess.check_output([sys.executable, '-B', TOOLS/'dm_trial/decode.py',
                                      kind, p], text=True, timeout=10)
    return json.loads(result)


def static_samples(root):
    stops = []
    for axis in range(5, 9):
        r = checked(f'stop-{axis}', root/f'v2-stop-{axis}')
        require(not r['motion_permitted'] and r['stop']['queries'] == 16 and
                not r['stop']['active_stop_verified'], "失能核对失败")
        stops.append(r['stop'])
    pair = checked('02-pair', root/'pair')
    sample = root/'input2'
    inputs = checked('01-input', sample)
    data = raw(sample/'raw.bin')
    count, = struct.unpack_from('<I', data)
    rx = list(struct.iter_unpack('<3I', data[4:4+count*12]))
    require(len(rx) == count and all(a[0] < b[0] for a,b in zip(rx,rx[1:])), "输入时钟异常")
    drops = []
    events = inputs['events']
    for a,b in zip(events,events[1:]):
        if not a['enabled'] or b['enabled']:
            continue
        j = next((i for i in range(1, len(rx)-1) if 0 <= b['ms']-rx[i][0] <= 4), None)
        require(j is not None and rx[j][1] & 2047 == 1493 and b['sa'] == 0 and
                [v[2] for v in rx[j-1:j+2]] == [1,3,1], "无法从原始失帧核对 SA 撤销")
        drops.append(dict(frame_lost_ms=rx[j][0], permit_lost_ms=b['ms'],
                          observed_delay_ms=b['ms']-rx[j][0]))
    require(len(drops) == 2, "缺少两次 SA 中断记录")
    return dict(disabled_probes=stops, communication=pair['communication'],
                pair=pair['trace'], timeout_raw=pair['timeout_raw'], sa_interruptions=drops,
                active_stop_verified=False, watchdog_verified=False, motion_permitted=False)


def sensor_samples(root):
    for sub in ('fusion','regs','timeout5','after'):
        readback(root/sub)
    before, after = (raw(root/p/'regs.bin') for p in ('regs','after'))
    require(before == after and len(before) == 1028 and before[4:516] == before[516:],
            "临时测试前后寄存器不一致")
    n = struct.unpack('<32I',raw(root/'timeout5/notes.bin'))
    require(n[0] == 6 and n[1:5] == (0,)*4 and n[9:13] == (3,0x09550005,400,400)
            and n[14:18] == (3,0x09550005,0,0) and n[18:22] == (0xffffffff,)*4
            and n[22:26] == (0,)*4, "5 号寄存器试验回读异常")
    regs = doc(root/'after/registers.json')
    timeout = [regs[str(i)]['TIMEOUT'] for i in range(5,9)]
    require(timeout == [0]*4 and all(len(regs[str(i)])==16 for i in range(5,9)),
            "此摘要只适用于已核对的 16 项静态寄存器记录")
    result = doc(root/'fusion/fused.json')
    with (root/'fusion/fusion.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    require(len(rows) == result['ok'] == result['good'] == 2500 and
            all(int(r['ms']) == 4*(i+1) and int(r['wheels_valid']) == 1 for i,r in enumerate(rows))
            and all(not result[k] for k in ('overruns','other','invalid','esr','bad','wheel_trip',
                                           'rejected','conflicts','late','invalid_wheel_cycles')),
            "静态同步采样记录异常")
    return dict(stationary=True, wheel_counts=result['counts'], wheel_frames=sum(result['counts']),
                cycles=len(rows), period_ms=4, verified_registers_per_motor=16,
                register_dump_sha256=sha256(before).hexdigest(), timeout5_readback=[0,400,0],
                final_timeout_raw=timeout, watchdog_verified=False, active_stop_verified=False,
                motion_permitted=False)


def watchdog_observation(root, axis=5):
    """复核一次未下发运动目标的试验。5 号单独清错，6～8 号各有一次连续记录。"""
    def words(folder):
        data = raw(folder/'notes.bin')
        return struct.unpack(f'<{len(data)//4}I', data)
    require(axis in range(5,9), "不支持的轴")
    if axis == 5:
        trial, final = root/'ready', root/'after-clear'
        readback(root)
        readback(root/'clear')
        c = words(root/'clear')
        require(words(root)[31] == 0 and c[64:67] == (16,1,1)
                and all(c[i]&255 == 5 for i in range(32,64,2)), "5 号清错后失能复核不符")
    else:
        trial = root/str(axis)
        final = trial/'verification'
    readback(trial)
    h = words(trial)
    report = struct.unpack_from('<6I',raw(trial/'report.bin'))
    require(report == (0x59445a31,10,4,0,1,0) and h[30:32] == (63,1)
            and h[1:5] == h[22:26] == (0,)*4 and h[9:13] == (3,0x09550000|axis,400,400)
            and h[14:18] == (3,0x09550000|axis,0,0) and h[72:74] == (16,16)
            and h[64] == 0xffffffff and 25000 <= h[48]-h[42] <= 25100,
            f"{axis} 号临时配置、使能次数、查询时序或恢复不符")
    slots = [32,40,48,56,*range(80,208,8)]
    if axis != 5:
        require(len(h)==400 and h[398]==axis and h[0]==8 and h[74:76]==(1,16)
                and h[208]==0xffffffff, f"{axis} 号清错记录不符")
        slots += [232,240,248,*range(256,384,8)]
    else:
        require(len(h)==224 and h[0]==6, "5 号记录格式不符")
    last = 0
    for k in slots:
        expected = axis | (0x10 if k==40 else 0xd0 if 48<=k<=232 else 0)
        submit, status, tx, rx, lo, hi, ok = h[k:k+7]
        data = struct.pack('<II',lo,hi)
        require(last < submit < tx < rx and rx-submit < 1800 and status == 3 and ok == 1
                and data[0] == expected and int.from_bytes(data[1:3],'big') ==
                (28513,28263,35292,28778)[axis-5], f"{axis} 号应答、位置或时序异常")
        last = rx
    result = checked('00-pose',final)
    registers = sha256(raw(final/'regs.bin')).hexdigest()
    require(result['timeout_raw'] == [0]*4 and result['communication']['passed']
            and registers == 'ec88111b3eff8aaa695a0e6dfb1fd53f44ceb8d2925980b8656123bae2b66463',
            f"{axis} 号试验后八台通信或整组寄存器与试验前不符")
    return dict(axis=axis, trial_timeout_raw=400, motor_enable_count=1,
                first_poll_us=h[48]-h[42], first_fault_reply_us=h[51]-h[42],
                fault_reply=struct.pack('<II',*h[52:54]).hex(), disable_submit_us=h[56]-h[42],
                latched_after_disable_count=16, disabled_after_clear_count=16,
                notes_sha256=sha256(raw(trial/'notes.bin')).hexdigest(),
                register_dump_sha256=registers, final_timeout_raw=result['timeout_raw'],
                exact_exit_time_us=None, movement_commanded=False,
                active_braking_verified=False, motion_permitted=False)
