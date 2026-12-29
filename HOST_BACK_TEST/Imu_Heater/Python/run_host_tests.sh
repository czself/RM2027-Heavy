#!/usr/bin/env bash
# 编译纯 C 控制器和模拟测温测试，执行完自动清理临时目录。
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -I"$here/../../BaseLibrary" "$here/../../BaseLibrary/Temperature_Hold.c" "$here/test_imu_heater.c" -lm -o "$out/test_imu_heater"
if [[ $# -eq 0 ]]; then
    if [[ -n "${RM_HOST_ARTIFACT_DIR:-}" ]]; then
        "$out/test_imu_heater" --trace "$RM_HOST_ARTIFACT_DIR/imu-heater.csv"
    else
        "$out/test_imu_heater"
    fi
elif [[ $# -eq 2 && "$1" == "--report" ]]; then
    "$out/test_imu_heater" --trace "$out/trace.csv"
    python3 "$here/Python/render_report.py" "$out/trace.csv" "$2"
else
    echo '用法 bash run_host_tests.sh [--report 输出.html]' >&2
    exit 2
fi
