#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
MODULE="$HERE/../../Wheel_kinematics"
OUTPUT="$(mktemp -d)"
trap 'rm -rf "$OUTPUT"' EXIT
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -I"$MODULE" \
    "$MODULE/MecanumWheel.c" "$MODULE/HeavyWheel.c" "$HERE/test_mecanum.c" -lm -o "$OUTPUT/test_mecanum"
"$OUTPUT/test_mecanum"
