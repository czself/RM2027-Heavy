"""离线复核已有 2834 记录。参数是标定目录，不访问板子。"""
import csv
import json
import struct
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/dm_review"))
import review


def reject(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError(f"意外接受了 {fn.__name__} 的不适用记录")


def check(folder):
    paths = [folder / f"pose{i}.json" for i in range(35, 40)]
    result = review.snapshots(paths)
    assert result["samples_per_axis"] == 80 and not result["motion_permitted"]
    assert result["code_ranges"] == dict(zip(review.IDS, [[p,p] for p in (28513,28263,35245,28792)]))
    assert result["leg_query_offset_us"] == [733,1096]
    assert result["same_axis_query_interval_us"] == [24416,25565]
    reject(review.snapshots, paths[::-1])
    reject(review.snapshots, [paths[0],paths[0]])
    reject(review.snapshots, [folder / "pose16.json"])
    data = json.loads(paths[0].read_text())
    # 同一条实际反馈不能冒充另一轴。无效的记录只验证拒绝路径。
    reject(review.unpack, 6, data["pose"][0]["raw"])
    pair = [r for r in data["pose"] if r["id"] in (7,8)]
    reject(review.paired, pair)
    reject(review.paired, pair[:2])
    # 单独核对对齐计算，沿用这份静态记录的查询时刻，不作为高频或受控运动证据。
    static = {i: [(r['us'], int(r['raw'][2:6], 16), r['status'], r['rad_s'], r['nm'])
                  for r in pair if r['id'] == i] for i in (7, 8)}
    a, b = static[8][1][0], static[7][-5][0]
    result = review._aligned(static, [a,b], b)
    assert result['max_delta_difference_deg'] == 0 and not result['load_verified']
    assert all(r['after_release_peak_abs_deg'] == r['hold_drift_deg'] == 0
               for r in result['axes'].values())
    assert all(not r['enabled_samples'] for r in result['axes'].values())
    radio = review.radio(folder)
    assert radio['frame_lost'] == 82 and radio['max_clean_gap_ms'] == 44
    changes = sum(radio['disabled_transitions'].values(), [])
    assert len(changes) == 4 and not any(c['sa_next']==2 for c in changes)
    reject(review.probe, (folder/"board-only/dm-stop-adjusted/stop.bin").read_bytes(), 5)
    reject(review.stop_report, folder/"board-only/dm-stop/test.json")
    stops = review.stop_report(folder/"board-only/dm-stop-adjusted/test.json")
    assert stops["total_us"] == 1591 and not stops["active_stop_verified"]
    assert all(r["before_code"] == r["reply_code"] == r["after_code"]
               for r in stops["axes"].values())
    print("PASS 320 static frames, 4 disabled replies, 1815 receiver frames, "
          "alignment on static data, 8 rejection checks")


def check_repowered(folder):
    """复查第二次上电时的完整记录，拒绝误用前一轮未完成的 StopLog。"""
    for axis in review.IDS:
        reject(review.probe, (folder/f'stop-{axis}/stop.bin').read_bytes(), axis)
        path = folder / f'v2-stop-{axis}'
        actual = review.snapshots([path/'actual.json'])
        assert actual['files'][0]['timeout_raw'] == [0]*4
        log = review.probe((path/'stop.bin').read_bytes(), axis)
        assert log['queries'] == 16 and not log['active_stop_verified']
        assert log['code_range'] == ([28512, 28513] if axis == 5 else [log['code']]*2)
        assert (path/'ram.bin').read_bytes() == (path/'readback.bin').read_bytes()
    with (folder/'pair/legs.csv').open(newline='') as f:
        pair = review.paired(csv.DictReader(f))
    assert not pair['load_verified'] and not pair['max_delta_difference_deg']
    assert all(x['samples'] == 255 and not x['enabled_samples'] for x in pair['axes'].values())
    raw = (folder/'input2/raw.bin').read_bytes()
    count, = struct.unpack_from('<I', raw)
    assert count == 3144
    records = list(struct.iter_unpack('<III', raw[4:4+12*count]))
    assert all(a[0] < b[0] for a,b in zip(records,records[1:]))
    events = json.loads((folder/'input2/events.json').read_text())['events']
    stops = [b for a,b in zip(events,events[1:]) if a['enabled'] and not b['enabled']]
    assert len(stops) == 2
    for event, stamp in zip(stops, (32752,35603)):
        assert event['sa'] == 0 and 0 <= event['ms']-stamp <= 4
        assert int(event['word'], 16) & 0xfff == 2048
        i = next(i for i,r in enumerate(records) if r[0] == stamp)
        assert records[i][1] & 2047 == 1493
        assert [r[2] for r in records[i-1:i+2]] == [1,3,1]
    assert all(r[2] == 7 for r in records[-205:])
    print('PASS 4 disabled probes, 64 new replies, paired RX, 2 SA interruptions, failsafe')


if __name__ == "__main__":
    check(Path(sys.argv[1]))
    if len(sys.argv) > 2:
        check_repowered(Path(sys.argv[2]))
