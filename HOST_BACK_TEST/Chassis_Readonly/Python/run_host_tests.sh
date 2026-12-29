#!/usr/bin/env bash
# 本机关联真实测试入口、解码与解算实现，CAN 队列和微秒时钟由测试桩提供。
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=1 \
    -I"$ROOT/HOST_BACK_TEST/Dual_Board/host" -I"$ROOT/Connection" -I"$ROOT/Data_Transmit" \
    -I"$ROOT/Extern" -I"$ROOT/Wheel_kinematics" \
    "$HERE/test_chassis_readonly.c" "$ROOT/Test/Readonly/Chassis_Readonly/Chassis_Readonly.c" \
    "$ROOT/Data_Transmit/Mc02CanProtocol.c" "$ROOT/Wheel_kinematics/HeavyWheel.c" \
    "$ROOT/Wheel_kinematics/MecanumWheel.c" -lm -o "$OUT/test_readonly"
"$OUT/test_readonly"
