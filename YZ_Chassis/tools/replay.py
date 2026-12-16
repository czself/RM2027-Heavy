#!/usr/bin/env python3
"""Build a self-contained local HTML replay of yz_sim CSV files."""
import csv
import json
import math
import sys
from pathlib import Path


def read(path):
    with path.open(encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if not rows or rows[-1]["stage"] not in {"drive", "done"}:
        raise ValueError(f"Incomplete simulation: {path}")
    # Keep all transitions and one frame per 20 ms for the display.
    frames = []
    for i, row in enumerate(rows):
        if i % 5 and i != len(rows) - 1 and all(
                row[k] == rows[i-1][k] for k in ("stage", "sa", "sd")):
            continue
        frame = {k: float(v) for k, v in row.items() if k != "stage"}
        if not all(map(math.isfinite, frame.values())):
            raise ValueError("non-finite trace")
        frame["stage"] = row["stage"]
        frames.append(frame)
    return frames


def descent(path):
    with path.open(encoding="utf-8") as file:
        rows = [row for row in csv.DictReader(file) if row["cycle"] == "1"]
    frames = []
    offset = float(rows[0]["ms"]) - 4
    for i, row in enumerate(rows):
        if i % 3 and i != len(rows)-1:
            continue
        frame = {k: float(v) for k, v in row.items()}
        frame["ms"] -= offset
        frame["x_m"] = frame["front_x_m"]
        frame["stage"] = "drop"
        frame["left_q_rad"] = frame["right_q_rad"] = math.radians(-43)
        frame["axle_tilt_deg"] = math.degrees(math.atan2(
            frame["front_rise_m"]-frame["rear_rise_m"], frame["front_x_m"]-frame["rear_x_m"]))
        frames.append(frame)
    if frames[-1]["rear_x_m"] <= 0 or abs(frames[-1]["rear_rise_m"]) > 0.002:
        raise ValueError("incomplete descent")
    return frames


def main(folder, output):
    traces = {key: read(folder / (key + ".csv")) for key in ("drive", "100", "150", "200")}
    if (folder / "slalom.csv").exists():
        traces["slalom"] = read(folder / "slalom.csv")
    if (folder / "down.csv").exists():
        traces["drop"] = descent(folder / "down.csv")
    template = Path(__file__).with_name("replay.html").read_text(encoding="utf-8")
    payload = json.dumps(traces, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    output.write_text(template.replace("/*YZ_TRACES*/null", payload), encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("Usage: replay.py trace_folder replay.html")
    main(Path(sys.argv[1]), Path(sys.argv[2]))
