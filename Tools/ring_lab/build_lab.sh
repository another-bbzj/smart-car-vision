#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT="${RING_BUILD_DIR:-$ROOT/build/ring/bin}"
mkdir -p "$OUT"

# Build Linux shared controller
cc -std=c99 -O2 -shared -fPIC -Wall -Wextra -Werror \
    -DTRACK_YELLOW_BYPASS_ENABLE=0 \
    -I "$ROOT/Tests/stubs" -I "$ROOT/CODE" \
    "$ROOT/Tools/ring_lab/controller.c" \
    "$ROOT/CODE/Proto_Vision.c" \
    "$ROOT/CODE/Proto_VisionStatus.c" \
    "$ROOT/CODE/Track_Fsm.c" \
    "$ROOT/CODE/Task_Fsm.c" \
    "$ROOT/CODE/Pid.c" \
    "$ROOT/CODE/Proto_Bluetooth.c" \
    "$ROOT/CODE/Sudoku.c" \
    -lm -o "$OUT/libcontroller.so"
echo "Built $OUT/libcontroller.so"

# Build vision adapter using precompiled calibration LUT + OpenCV4
BUILD_DIR="${VISION_BUILD_DIR:-/tmp/smart_car_vision_build}"
mkdir -p "$BUILD_DIR"
LUT_OBJ="$BUILD_DIR/calibration_tables.o"
if [ ! -f "$LUT_OBJ" ]; then
    g++ -std=c++17 -O2 -c "$ROOT/vision_inspection/vision/calibration_tables.cpp" -o "$LUT_OBJ"
fi
read -r -a OPENCV_CFLAGS <<< "$(pkg-config --cflags opencv4)"
read -r -a OPENCV_LIBS   <<< "$(pkg-config --libs opencv4)"

g++ -std=c++17 -O3 -fno-math-errno -Wall -Wextra \
    -DVISION_USE_EXTERN_TABLES \
    -I "$ROOT/vision_inspection/vision" \
    "$ROOT/Tools/ring_lab/adapter.cpp" "$LUT_OBJ" \
    -o "$OUT/adapter" \
    "${OPENCV_CFLAGS[@]}" "${OPENCV_LIBS[@]}" -pthread -lz
echo "Built $OUT/adapter"
