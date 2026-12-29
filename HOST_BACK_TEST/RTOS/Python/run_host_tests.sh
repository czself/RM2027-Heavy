#!/usr/bin/env bash
# 使用工程生成的任务入口和 CMSIS 声明，内核行为由主机桩提供。
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
root="$(cd "$here/../.." && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror \
    -I"$here/host" -I"$root/HOST_BACK_TEST/Dual_Board/host" -I"$root/Connection" \
    -I"$root/Core/Inc" -I"$root/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2" \
    "$here/test_rtos.c" -o "$out/rtos"
"$out/rtos"
