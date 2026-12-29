#!/usr/bin/env bash
# 双板协议与路由主机回归，不连接硬件。
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
COMPILER="${CC:-gcc}"
"$COMPILER" -std=c11 -I"$ROOT/Connection" -I"$ROOT/RC_Control_Computation" \
    "$ROOT/Connection/Two_Board.c" "$HERE/test_link.c" -o "$OUT/link"
"$OUT/link"
for role in 1 2; do
    "$COMPILER" -std=c11 -I"$ROOT/BaseLibrary" -I"$ROOT/BoardSupport" -I"$ROOT/Data_Transmit" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" \
        "$ROOT/Data_Transmit/Mc02CanProtocol.c" "$HERE/test_dual_route.c" -lm -o "$OUT/role$role"
    "$OUT/role$role"
done
for role in 1 2; do
    "$COMPILER" -std=c11 -Wall -Wextra -Werror \
        -I"$HERE/host" -I"$ROOT/Data_Transmit" -I"$ROOT/HOST_BACK_TEST/Imu_Readonly/host" -I"$ROOT/Core/Inc" -I"$ROOT/BaseLibrary" -I"$ROOT/BoardSupport" -I"$ROOT/Data_Transmit" \
        -I"$ROOT/Connection" -I"$ROOT/RC_Control_Computation" \
        -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" \
        "$ROOT/Applcation/Faimly.c" \
        "$ROOT/Connection/LowerBoard.c" "$ROOT/Connection/UpperBoard.c" \
        "$ROOT/Connection/Two_Board_Service.c" "$ROOT/Connection/Two_Board.c" \
        "$HERE/test_board_runtime.c" -o "$OUT/runtime$role"
    "$OUT/runtime$role"
done
"$COMPILER" -std=c11 -Wall -Wextra -Werror -I"$HERE/host" -I"$ROOT/Data_Transmit" \
    "$ROOT/Data_Transmit/Uart1_Buffer.c" "$HERE/test_uart_buffer.c" -o "$OUT/uart"
"$OUT/uart"
