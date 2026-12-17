#!/usr/bin/env bash
# Cross-build the real R5 task code with simulated peripherals for MPS2-AN386.
set -euo pipefail
cd "$(dirname "$0")/../../.."
qemu="${QEMU_SYSTEM_ARM:-qemu-system-arm}"
cc="${ARM_CC:-arm-none-eabi-gcc}"
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT
k=third_party/freertos_kernel
y=YZ_Chassis
"$cc" -std=gnu11 -Os -g -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -ffunction-sections -fdata-sections -Wl,--gc-sections --specs=nosys.specs -nostartfiles \
    -DYZ_QEMU_M4=1 -DYZ_NVIC_BITS=8 -DYZ_FREERTOS=1 -DYZ_DRIVE_BOARD=1 \
    -DYZ_STANDALONE_WHEELS=1 -DYZ_CHASSIS_IMU=1 \
    -I"$y/tests/io" -I"$y/rtos" -I"$y" -I"$y/motion" -I"$k/include" -I"$k/portable/GCC/ARM_CM4F" \
    -IMotor_Drivers -IWheel_kinematics -IRC_Control_Computation -IPID -IExtern/Classic \
    "$k"/{list,queue,tasks}.c "$k/portable/GCC/ARM_CM4F/port.c" \
    "$y"/rtos/*.c "$y"/app/*.c "$y"/{yz_can,yz_cascade,yz_chassis,yz_geometry}.c \
    "$y"/board/{yz_port,yz_profile}.c "$y"/board/drive/{yz_settings,yz_io}.c \
    "$y"/motion/{yz_motion,yz_frames,yz_imu,yz_radio,yz_power}.c \
    Motor_Drivers/{3508_Driver,DM_ControlMode,DM_J4310_2EC_Driver,DM_J4340_2EC_Driver}.c \
    Wheel_kinematics/MecanumWheel.c Extern/Classic/Chassis_SpeedControl.c \
    PID/PID.c RC_Control_Computation/ET08.c Core/Src/syscalls.c "$y/tests/rtos/qemu.c" \
    -T "$y/tests/rtos/mps2.ld" -lm -o "$build/rtos-test.elf"
timeout 25s "$qemu" -M mps2-an386 -cpu cortex-m4 -nographic -monitor none -serial none \
    -icount shift=0,align=off,sleep=off -semihosting-config enable=on,target=native \
    -kernel "$build/rtos-test.elf"
