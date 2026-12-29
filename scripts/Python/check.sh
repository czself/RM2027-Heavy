#!/usr/bin/env bash
# 在当前工程执行主机回归、两板正式构建与底盘、IMU 只读和低速驱动专项构建，不烧录。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
PLATFORM=""
if [[ "${1:-}" == "--help" ]]; then
    printf '%s\n' '用法 bash scripts/Python/check.sh [--platform ststm32@20.1.0]' \
        '不传 --platform 时，按 platformio.ini 使用本机默认的 STM32 平台。'
    exit 0
fi
if [[ $# -gt 0 ]]; then
    if [[ $# -ne 2 || "$1" != "--platform" ]]; then
        printf '%s\n' '参数错误，请运行 bash scripts/Python/check.sh --help' >&2
        exit 2
    fi
    PLATFORM="$2"
fi
python3 "$ROOT/HOST_BACK_TEST/Python/host_regression.py"
if [[ -z "$PLATFORM" ]]; then
    exec pio run --project-dir "$ROOT" -e mc02_board1 -e mc02_board2 -e mc02_chassis_readonly -e mc02_imu_readonly -e mc02_chassis_speed
fi
CONFIG="$(mktemp --suffix=.ini)"
trap 'rm -f "$CONFIG"' EXIT
python3 - "$ROOT/platformio.ini" "$CONFIG" "$PLATFORM" <<'PY'
from pathlib import Path
import re
import sys
source, output, platform = sys.argv[1:]
text = Path(source).read_text()
text, count = re.subn(r'^platform\s*=.*$', lambda match: 'platform = ' + platform, text, flags=re.M)
if count != 1:
    raise SystemExit('无法唯一定位 platform 配置')
Path(output).write_text(text)
PY
printf '本次构建临时指定 %s\n' "$PLATFORM"
pio run --project-dir "$ROOT" --project-conf "$CONFIG" -e mc02_board1 -e mc02_board2 -e mc02_chassis_readonly -e mc02_imu_readonly -e mc02_chassis_speed
