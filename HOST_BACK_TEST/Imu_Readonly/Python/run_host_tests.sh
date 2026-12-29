#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
root="$(cd "$here/../.." && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
common=(-std=c11 -Wall -Wextra -Werror -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=1
  -I"$here/host" -I"$root/HOST_BACK_TEST/Dual_Board/host" -I"$root/Connection" -I"$root/Data_Transmit"
  -I"$root/BaseLibrary" "$root/BaseLibrary/Imu.c" -I"$root/BoardSupport" "$root/BoardSupport/IMU/Bmi088.c" "$here/host/FakeImu.c")
"${CC:-gcc}" "${common[@]}" "$here/test_imu.c" "$root/Test/Readonly/Imu_Readonly/Imu_Readonly.c" -o "$out/test_imu"
"$out/test_imu"

# 默认分支不显式指定开关，防止误将工程默认值改为开启。
for mode in default enabled; do
  flags=()
  if [[ "$mode" == enabled ]]; then flags=(-DIMU_HEATER_ENABLE=1 -DTEST_PWM_ENABLED); fi
  "${CC:-gcc}" "${common[@]}" "${flags[@]}" \
    "$root/BaseLibrary/Temperature_Hold.c" "$root/BoardSupport/IMU/ImuService.c" "$here/test_imu_service.c" -o "$out/$mode"
  "$out/$mode"
done
