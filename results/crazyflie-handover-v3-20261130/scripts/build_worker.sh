#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
OUT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$OUT_ROOT/../.." && pwd)"
SRC="$SCRIPT_DIR"
BUILD="$OUT_ROOT/build"
mkdir -p "$BUILD"

H="$REPO_ROOT/evidence/crazyflie/harness"
DEPS="$H/.deps"
FW="$DEPS/crazyflie-firmware"
CTRL="$DEPS/crazyflie-controller"
BLOB="$DEPS/crazyflie-controller-blob"
RLT="$DEPS/rl-tools/include"

CFLAGS_COMMON=(
  -O3
  -fno-strict-aliasing
  -Wno-address-of-packed-member
  -Wno-absolute-value
  -Wno-unused-variable
  -Wno-unused-function
  -I"$H/stubs"
  -I"$H"
  -I"$CTRL"
  -I"$FW/src/modules/interface"
  -I"$FW/src/modules/interface/controller"
  -I"$FW/src/modules/interface/kalman_core"
  -I"$FW/src/modules/interface/outlierfilter"
  -I"$FW/src/hal/interface"
  -I"$FW/src/utils/interface"
  -I"$FW/src/utils/interface/lighthouse"
  -I"$FW/src/config"
  -I"$FW/src/drivers/interface"
  -I"$FW/src/platform/interface"
  -I"$RLT"
)

# Reuse firmware C objects from harness build (compile fresh locally so fully self-contained)
for src in \
  "$FW/src/utils/src/pid.c" \
  "$FW/src/utils/src/filter.c" \
  "$FW/src/utils/src/num.c" \
  "$FW/src/modules/src/power_distribution_quadrotor.c" \
  "$FW/src/modules/src/controller/attitude_pid_controller.c" \
  "$FW/src/modules/src/controller/position_controller_pid.c" \
  "$FW/src/modules/src/controller/controller_pid.c" \
  "$FW/src/modules/src/controller/controller_mellinger.c" \
  "$FW/src/modules/src/controller/position_controller_indi.c" \
  "$FW/src/modules/src/controller/controller_indi.c" \
  "$FW/src/modules/src/controller/controller_brescianini.c" \
  "$H/sim_hal.c"; do
  base=$(basename "$src" .c)
  clang -c "${CFLAGS_COMMON[@]}" "$src" -o "$BUILD/${base}.o"
done

clang -c "${CFLAGS_COMMON[@]}" -include "$H/stubs/cmsis_stub.h" "$CTRL/rl_tools_controller.c" -o "$BUILD/rl_tools_controller.o"
clang++ -std=c++17 -O3 -I"$H/stubs" -I"$H" -I"$BLOB" -I"$RLT" -c "$SRC/sim_executor_jk.cpp" -o "$BUILD/sim_executor_jk.o"
clang++ -std=c++17 -O3 "${CFLAGS_COMMON[@]}" "$SRC/cf_fuzz_worker.cpp" "$BUILD/"*.o -o "$BUILD/cf_fuzz_worker"
echo "Built: $BUILD/cf_fuzz_worker"
