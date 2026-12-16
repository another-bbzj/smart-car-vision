#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
if ! pkg-config --exists opencv4; then
    echo 'OpenCV development files missing: install libopencv-dev on Ubuntu/Orange Pi.' >&2
    exit 1
fi
TARGET="${1:-vision}"
case "$TARGET" in
    vision|main)
        SRC=main.cpp
        ;;
    test_*|all|--run|-r|--list|-l)
        TEST_SCRIPT=""
        for candidate in "../tests/build_tests.sh" "../test/build_tests.sh"; do
            if [[ -f "$candidate" ]]; then
                TEST_SCRIPT="$candidate"
                break
            fi
        done
        if [[ -z "$TEST_SCRIPT" ]]; then
            echo "Test script not found (checked ../tests/build_tests.sh and ../test/build_tests.sh)." >&2
            echo 'On Orange Pi with only smartcar/vision, run: bash build.sh vision' >&2
            exit 1
        fi
        exec bash "$TEST_SCRIPT" "$@"
        ;;
    *)
        echo 'Usage: bash build.sh [vision|main]' >&2
        echo 'For unit tests, run: bash ../tests/build_tests.sh [--run] [all|test_*]' >&2
        exit 1
        ;;
esac

for src in main.cpp img_handle.hpp ring_motion.hpp vision_link.hpp vision_serial.hpp bird_view.hpp track_config.hpp calibration_tables.cpp calibration/UndistInverseMap{H,W}.txt; do
    if [[ ! -s "$src" ]]; then
        echo "Missing or empty vision source: $PWD/$src" >&2
        exit 1
    fi
done
if ! grep -q 'RingMotionBuffer' main.cpp || ! grep -q 'RingApproachMemory' virtual_edge.hpp ||
   ! grep -q 'rememberedEntrySide' img_handle.hpp; then
    echo "Mismatched vision sources in $PWD. Sync main.cpp, headers and build.sh from the same working tree." >&2
    exit 1
fi

read -r -a OPENCV_CFLAGS <<< "$(pkg-config --cflags opencv4)"
read -r -a OPENCV_LIBS   <<< "$(pkg-config --libs opencv4)"
ARCH_FLAGS=""
if [ "$(uname -m)" = "aarch64" ]; then
    ARCH_FLAGS="-march=armv8-a -mtune=cortex-a53"
fi

# 缓存目录默认放到 /tmp，既保留 PCH + LUT 极速热编译，又避免 140 MB .gch 塞满源码目录
DEFAULT_BUILD_DIR="${HOME:-/tmp}/.cache/smart_car_vision_build"
if [[ -z "${HOME:-}" ]] || ! mkdir -p "$DEFAULT_BUILD_DIR" 2>/dev/null; then
    DEFAULT_BUILD_DIR="/tmp/smart_car_vision_build"
fi
BUILD_DIR="${VISION_BUILD_DIR:-$DEFAULT_BUILD_DIR}"
OUT_DIR="${VISION_OUT_DIR:-.}"
mkdir -p "$BUILD_DIR" "$OUT_DIR"

# 1. Precompile 4.9 MB LUT tables once into $BUILD_DIR/calibration_tables.o
LUT_OBJ="$BUILD_DIR/calibration_tables.o"
if [ ! -f "$LUT_OBJ" ] || [ calibration_tables.cpp -nt "$LUT_OBJ" ] || \
   [ calibration/UndistInverseMapH.txt -nt "$LUT_OBJ" ] || \
   [ calibration/UndistInverseMapW.txt -nt "$LUT_OBJ" ]; then
    g++ -std=c++17 -O2 $ARCH_FLAGS -c calibration_tables.cpp -o "$LUT_OBJ"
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
    g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra -I. "${OPENCV_CFLAGS[@]}" -x c++-header "$PCH_HDR" -o "$PCH_GCH"
fi

OUT_BIN="$OUT_DIR/$TARGET"
g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra -I. \
    -DVISION_USE_EXTERN_TABLES -fmax-errors=5 -include "$PCH_HDR" "$SRC" "$LUT_OBJ" -o "$OUT_BIN" \
    "${OPENCV_CFLAGS[@]}" "${OPENCV_LIBS[@]}" -pthread
echo "Built: $OUT_BIN"
