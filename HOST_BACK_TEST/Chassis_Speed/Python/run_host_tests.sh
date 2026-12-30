#!/usr/bin/env bash
# 主机编译正式驱动控制代码，模拟 CAN 反馈和电脑按键，不连接车辆。
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -DSTM32H723xx -DUSE_HAL_DRIVER \
    -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=1 -DUART1_RX_ENABLE=1 \
    -I"$ROOT/HOST_BACK_TEST/Can_Bus/host" \
    -I"$ROOT/HOST_BACK_TEST/Host_Trace" -I"$ROOT/Connection" -I"$ROOT/Data_Transmit" \
    -I"$ROOT/Test/Chassis_Speed" -I"$ROOT/BaseLibrary" -I"$ROOT/Extern" -I"$ROOT/Wheel_kinematics" -I"$ROOT/Core/Inc" \
    -I"$ROOT/Drivers/STM32H7xx_HAL_Driver/Inc" -I"$ROOT/Drivers/CMSIS/Include" \
    -I"$ROOT/Drivers/CMSIS/Device/ST/STM32H7xx/Include" \
    "$HERE/test_chassis_speed.c" "$ROOT/BaseLibrary/Pid.c" "$ROOT/HOST_BACK_TEST/Can_Bus/host/HostCan.c" \
    "$ROOT/Extern/classic/LegAssist.c" "$ROOT/Extern/classic/LegAssistCore.c" \
    "$ROOT/Data_Transmit/Mc02CanBus.c" "$ROOT/Data_Transmit/Mc02CanProtocol.c" \
    "$ROOT/Wheel_kinematics/HeavyWheel.c" "$ROOT/Wheel_kinematics/MecanumWheel.c" \
    -lm -o "$OUT/test_chassis_speed"
args=()
if [[ -n "${RM_HOST_ARTIFACT_DIR:-}" ]]; then args+=("$RM_HOST_ARTIFACT_DIR/chassis-speed.csv"); fi
"$OUT/test_chassis_speed" "${args[@]}" > "$OUT/reports.txt"
PYTHONDONTWRITEBYTECODE=1 python3 "$HERE/Python/test_panel.py" "$OUT/reports.txt"
