#!/usr/bin/env bash
set -euo pipefail

TESTS_DIR="$(cd -- "$(dirname -- "$0")" && pwd)"
VISION_DIR="$(cd -- "$TESTS_DIR/../vision" && pwd)"

if ! pkg-config --exists opencv4; then
    echo 'OpenCV development files missing: install libopencv-dev on Ubuntu/Orange Pi.' >&2
    exit 1
fi

ALL_TESTS=(
    test_frontend
    test_gap
    test_obstacles
    test_obstacle_task
    test_vision_link
    test_handshake
    test_serial_pty
    test_sudoku
    test_zebra
    test_curvature
    test_axle_frenet
    test_mpc
    test_edge_filter
    test_cross_fill
    test_ring_state
    test_ring_motion
    test_performance
    test_virtual_edge
    test_live_camera
)

RUN_AFTER_BUILD=0
TARGETS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --run|-r)
            RUN_AFTER_BUILD=1
            shift
            ;;
        --list|-l)
            printf '%s\n' "${ALL_TESTS[@]}"
            exit 0
            ;;
        -h|--help)
            echo 'Usage: bash build_tests.sh [--run] [all|test_name ...]'
            echo "Outputs compiled test binaries to $TESTS_DIR/bin/ (never into vision/)."
            exit 0
            ;;
        all)
            TARGETS+=("${ALL_TESTS[@]}")
            shift
            ;;
        *)
            TARGETS+=("$1")
            shift
            ;;
    esac
done

if [[ ${#TARGETS[@]} -eq 0 ]]; then
    echo 'Usage: bash build_tests.sh [--run] [all|test_name ...]' >&2
    exit 1
fi

read -r -a OPENCV_CFLAGS <<< "$(pkg-config --cflags opencv4)"
read -r -a OPENCV_LIBS   <<< "$(pkg-config --libs opencv4)"
ARCH_FLAGS=""
if [ "$(uname -m)" = "aarch64" ]; then
    ARCH_FLAGS="-march=armv8-a -mtune=cortex-a53"
fi

# 缓存目录放到 /tmp，测试可执行文件统一输出到 vision_inspection/tests/bin，绝不污染 vision/
BUILD_DIR="${VISION_BUILD_DIR:-/tmp/smart_car_vision_build}"
OUT_DIR="${VISION_TEST_OUT_DIR:-$TESTS_DIR/bin}"
mkdir -p "$BUILD_DIR" "$OUT_DIR"

# 1. Precompile 4.9 MB LUT tables once into $BUILD_DIR/calibration_tables.o
LUT_OBJ="$BUILD_DIR/calibration_tables.o"
if [ ! -f "$LUT_OBJ" ] || \
   [ "$VISION_DIR/calibration_tables.cpp" -nt "$LUT_OBJ" ] || \
   [ "$VISION_DIR/calibration/UndistInverseMapH.txt" -nt "$LUT_OBJ" ] || \
   [ "$VISION_DIR/calibration/UndistInverseMapW.txt" -nt "$LUT_OBJ" ]; then
    g++ -std=c++17 -O2 $ARCH_FLAGS -I"$VISION_DIR" \
        -c "$VISION_DIR/calibration_tables.cpp" -o "$LUT_OBJ"
fi

# 2. Precompile OpenCV + STL headers once into $BUILD_DIR/cv_pch.hpp.gch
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
    g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra \
        -I"$VISION_DIR" "${OPENCV_CFLAGS[@]}" -x c++-header "$PCH_HDR" -o "$PCH_GCH"
fi

for TARGET in "${TARGETS[@]}"; do
    EXTRA=()
    case "$TARGET" in
        test_frontend)                  SRC="$TESTS_DIR/test_frontend.cpp" ;;
        test_gap)                       SRC="$TESTS_DIR/test_gap.cpp" ;;
        test_obstacles)                 SRC="$TESTS_DIR/test_obstacles.cpp" ;;
        test_obstacle_task)             SRC="$TESTS_DIR/test_obstacle_task.cpp" ;;
        test_vision_link)               SRC="$TESTS_DIR/test_vision_link.cpp" ;;
        test_handshake)                 SRC="$TESTS_DIR/test_handshake.cpp" ;;
        test_serial_pty)                SRC="$TESTS_DIR/test_serial_pty.cpp"; EXTRA=(-lutil) ;;
        test_sudoku)                    SRC="$TESTS_DIR/test_sudoku.cpp" ;;
        test_zebra)                     SRC="$TESTS_DIR/test_zebra.cpp" ;;
        test_curvature)                 SRC="$TESTS_DIR/test_curvature.cpp" ;;
        test_axle_frenet)               SRC="$TESTS_DIR/test_axle_frenet.cpp" ;;
        test_mpc|test_mpc_controller)   SRC="$TESTS_DIR/test_mpc_controller.cpp" ;;
        test_edge_filter)               SRC="$TESTS_DIR/test_edge_filter.cpp" ;;
        test_cross_fill)                SRC="$TESTS_DIR/test_cross_fill.cpp" ;;
        test_ring_state)                SRC="$TESTS_DIR/test_ring_state.cpp" ;;
        test_ring_motion)               SRC="$TESTS_DIR/test_ring_motion.cpp" ;;
        test_performance)               SRC="$TESTS_DIR/test_performance.cpp" ;;
        test_virtual_edge)              SRC="$TESTS_DIR/test_virtual_edge.cpp" ;;
        test_live_camera)               SRC="$TESTS_DIR/test_live_camera.cpp" ;;
        *)
            echo "Unknown test target: $TARGET" >&2
            echo 'Use "bash build_tests.sh --list" to see available tests.' >&2
            exit 1
            ;;
    esac

    OUT_BIN="$OUT_DIR/$TARGET"
    g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra \
        -I"$VISION_DIR" -I"$TESTS_DIR" \
        -DVISION_USE_EXTERN_TABLES -fmax-errors=5 -include "$PCH_HDR" \
        "$SRC" "$LUT_OBJ" -o "$OUT_BIN" \
        "${OPENCV_CFLAGS[@]}" "${OPENCV_LIBS[@]}" -pthread "${EXTRA[@]}"
    echo "Built: $OUT_BIN"

    if [[ "$RUN_AFTER_BUILD" -eq 1 ]]; then
        "$OUT_BIN"
    fi
done
