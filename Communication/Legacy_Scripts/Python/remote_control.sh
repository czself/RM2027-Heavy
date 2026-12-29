#!/usr/bin/env bash
# TASK-027 climb_test 电脑键鼠遥控 GUI 启动脚本
# 用法: bash scripts/remote_control.sh [DAP序列号尾号/完整序列号，默认305410062834]
set -euo pipefail
cd "$(dirname "$0")/../.."
DAP="${1:-305410062834}"
exec python3 tools/climb_remote.py --dap "$DAP" --elf .pio/build/climb_test/firmware.elf
