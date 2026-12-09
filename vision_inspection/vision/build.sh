#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
if ! pkg-config --exists opencv4; then
    echo 'OpenCV development files missing: install libopencv-dev on Ubuntu/Orange Pi.' >&2
    exit 1
fi
TARGET="${1:-vision}"
case "$TARGET" in
    vision|main)        SRC=main.cpp ;;
    test_frontend)      SRC=../tests/test_frontend.cpp ;;
    test_gap)           SRC=../tests/test_gap.cpp ;;
    test_obstacles)     SRC=../tests/test_obstacles.cpp ;;
    test_obstacle_task) SRC=../tests/test_obstacle_task.cpp ;;
    test_vision_link)   SRC=../tests/test_vision_link.cpp ;;
    test_handshake)     SRC=../tests/test_handshake.cpp ;;
    test_serial_pty)    SRC=../tests/test_serial_pty.cpp EXTRA=-lutil ;;
    test_sudoku)        SRC=../tests/test_sudoku.cpp ;;
    test_zebra)         SRC=../tests/test_zebra.cpp ;;
    test_curvature)     SRC=../tests/test_curvature.cpp ;;
    test_axle_frenet)   SRC=../tests/test_axle_frenet.cpp ;;
    test_mpc)           SRC=../tests/test_mpc_controller.cpp ;;
    test_edge_filter)   SRC=../tests/test_edge_filter.cpp ;;
    test_cross_fill)    SRC=../tests/test_cross_fill.cpp ;;
    test_ring_state)    SRC=../tests/test_ring_state.cpp ;;
    test_performance)   SRC=../tests/test_performance.cpp ;;
    test_virtual_edge)  SRC=../tests/test_virtual_edge.cpp ;;
    test_live_camera)   SRC=../tests/test_live_camera.cpp ;;
    *) echo 'Usage: bash build.sh [vision|main|test_*]' >&2; exit 1 ;;
esac

read -r -a OPENCV_CFLAGS <<< "$(pkg-config --cflags opencv4)"
read -r -a OPENCV_LIBS   <<< "$(pkg-config --libs opencv4)"
ARCH_FLAGS=""
if [ "$(uname -m)" = "aarch64" ]; then
    ARCH_FLAGS="-march=armv8-a -mtune=cortex-a53"
fi

# 缓存目录默认放到 /tmp，既保留 PCH + LUT 极速热编译，又避免 140 MB .gch 塞满源码目录
BUILD_DIR="${VISION_BUILD_DIR:-/tmp/smart_car_vision_build}"
mkdir -p "$BUILD_DIR"

# 1. Precompile 4.9 MB LUT tables once into .build/calibration_tables.o
LUT_OBJ="$BUILD_DIR/calibration_tables.o"
if [ ! -f "$LUT_OBJ" ] || [ calibration_tables.cpp -nt "$LUT_OBJ" ] || \
   [ calibration/UndistInverseMapH.txt -nt "$LUT_OBJ" ] || \
   [ calibration/UndistInverseMapW.txt -nt "$LUT_OBJ" ]; then
    g++ -std=c++17 -O2 $ARCH_FLAGS -c calibration_tables.cpp -o "$LUT_OBJ"
fi

# 2. Precompile OpenCV + STL headers once into .build/cv_pch.hpp.gch
PCH_HDR="$BUILD_DIR/cv_pch.hpp"
PCH_GCH="$BUILD_DIR/cv_pch.hpp.gch"
if [ ! -f "$PCH_HDR" ]; then
    cat > "$PCH_HDR" << 'EOF'
#ifndef VISION_CV_PCH_HPP
#define VISION_CV_PCH_HPP
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <vector>
#endif
EOF
fi
if [ ! -f "$PCH_GCH" ] || [ "$PCH_HDR" -nt "$PCH_GCH" ]; then
    g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra -I. "${OPENCV_CFLAGS[@]}" -x c++-header "$PCH_HDR" -o "$PCH_GCH"
fi

g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra -I. \
    -include "$PCH_HDR" "$SRC" "$LUT_OBJ" -o "$TARGET" \
    "${OPENCV_CFLAGS[@]}" "${OPENCV_LIBS[@]}" -pthread ${EXTRA:-}
echo "Built: $TARGET"
