"""Convert an existing four-wheel trial memory capture to CSV. File input only."""

import csv
from pathlib import Path
import struct
import sys


FORMATS = {0x595A4631: ("speed", 750, struct.Struct("<II16h")),
           0x595A4632: ("cascade", 650, struct.Struct("<II20h"))}
FIELDS = ("mode", "ms", "cycle", "stage", "direction", "id", "target_rpm",
          "rpm", "command_raw", "current_raw", "error_urad")


def decode(raw):
    if len(raw) < 320:
        raise ValueError("短测记录头不完整")
    magic = struct.unpack_from("<I", raw)[0]
    if magic not in FORMATS:
        raise ValueError("短测格式标记不匹配")
    mode, capacity, fmt = FORMATS[magic]
    count = struct.unpack_from("<I", raw, 120)[0]
    if not 0 < count <= capacity or len(raw) < 320 + fmt.size * count:
        raise ValueError("没有完整的短测记录，检查记录数与文件长度")
    rows = []
    previous = None
    for n in range(count):
        ms, tag, *values = fmt.unpack_from(raw, 320 + n * fmt.size)
        cycle, tag = divmod(tag, 100)
        stage, direction = divmod(tag, 10)
        if not (1 <= cycle <= 6 and 3 <= stage <= 6 and 1 <= direction <= 4):
            raise ValueError(f"第 {n + 1} 条记录的动作或方向无效")
        if previous is not None and not 0 < (ms - previous) % 2**32 < 2**31:
            raise ValueError(f"第 {n + 1} 条记录的时间无效")
        previous = ms
        for i in range(4):
            # The angle loop is inactive when coasting. An empty field is not a zero error.
            error = values[16+i] if mode == "cascade" and stage == 5 else ""
            rows.append((mode, ms, cycle, stage, direction, i+1, values[i],
                         values[8+i], values[4+i], values[12+i], error))
    return rows


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: decode.py report.bin > samples.csv")
    try:
        samples = decode(Path(sys.argv[1]).read_bytes())
        writer = csv.writer(sys.stdout, lineterminator="\n")
        writer.writerow(FIELDS)
        writer.writerows(samples)
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
