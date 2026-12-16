#!/usr/bin/env bash
# Rebuild the volatile experiment offline. This script never connects to a probe.
set -euo pipefail
variant=()
name=bench
if [[ ${1:-} == --cascade ]]; then
    variant=(-DYZ_TRIAL_CASCADE)
    name=bench-cascade
    shift
fi
if (( $# > 1 )) || [[ ${1:-} == -* ]]; then
    echo 'Usage: build.sh [--cascade] [output-directory]' >&2
    exit 2
fi
src=$(cd "$(dirname "$0")" && pwd)
out=${1:-$(mktemp -d)}
mkdir -p "$out"
out=$(cd "$out" && pwd)
cd "$src/../.."
arm-none-eabi-gcc "${variant[@]}" -Os -Wall -Wextra -Werror -mcpu=cortex-m4 -mthumb \
    -mfpu=fpv4-sp-d16 -mfloat-abi=hard -std=c11 -fno-common \
    -ffunction-sections -fdata-sections -DSTM32F407xx -DHSE_VALUE=12000000U -DYZ_WHEEL_TRIAL_RAM \
    -I. -Imotion -I../Wheel_kinematics -I../Motor_Drivers -I../Core/Inc \
    -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../RC_Control_Computation \
    -I../Extern/Classic -I../PID -I../Drivers/CMSIS/Include \
    -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include \
    -nostartfiles -T"$src/only.ld" -Wl,--gc-sections \
    "$src/main.c" "$src/bench.c" motion/yz_radio.c board/yz_profile.c \
    yz_chassis.c yz_can.c yz_geometry.c yz_cascade.c ../Wheel_kinematics/MecanumWheel.c \
    ../Motor_Drivers/DM_ControlMode.c ../RC_Control_Computation/ET08.c \
    ../PID/PID.c ../Extern/Classic/Chassis_SpeedControl.c \
    -lm -lc -lgcc -o "$out/$name.elf"
arm-none-eabi-objcopy -O binary "$out/$name.elf" "$out/$name.bin"
arm-none-eabi-size "$out/$name.elf"
sha256sum "$out/$name.bin"
