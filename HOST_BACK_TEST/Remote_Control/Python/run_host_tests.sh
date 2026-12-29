#!/usr/bin/env bash
# 每个场景独立启动，复现板1上电后的唯一接收实例。
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
root="$(cd "$here/../.." && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -I"$here/host" \
    -I"$root/Data_Transmit" -I"$root/RC_Control_Computation" \
    "$root/Data_Transmit/Uart5_Receive.c" "$root/RC_Control_Computation/"*.c \
    "$here/test_rc_dma.c" -o "$out/remote"
for scenario in et08 wrap dt7 recover overwrite normal; do
    "$out/remote" "$scenario"
done
