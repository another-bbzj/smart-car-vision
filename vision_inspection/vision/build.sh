#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
if ! pkg-config --exists opencv4; then
    echo 'OpenCV development files missing: install libopencv-dev on Ubuntu/Orange Pi.' >&2
    exit 1
fi
TARGET="${1:-vision}"
case "$TARGET" in
    vision|main) SRC=main.cpp ;;
    test_frontend) SRC=test_frontend.cpp ;;
    test_gap) SRC=test_gap.cpp ;;
    test_obstacles) SRC=test_obstacles.cpp ;;
    test_obstacle_task) SRC=test_obstacle_task.cpp ;;
    test_vision_link) SRC=test_vision_link.cpp ;;
    test_handshake) SRC=test_handshake.cpp ;;
    test_serial_pty) SRC=test_serial_pty.cpp EXTRA=-lutil ;;
    test_sudoku) SRC=test_sudoku.cpp ;;
    test_zebra) SRC=test_zebra.cpp ;;
    test_curvature) SRC=test_curvature.cpp ;;
    test_edge_filter) SRC=test_edge_filter.cpp ;;
    test_cross_fill) SRC=test_cross_fill.cpp ;;
    test_ring_state) SRC=test_ring_state.cpp ;;
    test_performance) SRC=test_performance.cpp ;;
    test_virtual_edge) SRC=test_virtual_edge.cpp ;;
    test_live_camera) SRC=test_live_camera.cpp ;;
    test_run) SRC=test_run.cpp ;;
    *) echo 'Usage: bash build.sh [vision|main|test_frontend|test_gap|test_obstacles|test_obstacle_task|test_vision_link|test_handshake|test_sudoku|test_zebra|test_curvature|test_edge_filter|test_cross_fill|test_ring_state|test_performance|test_virtual_edge|test_live_camera|test_run]' >&2; exit 1 ;;
esac
read -r -a OPENCV_FLAGS <<< "$(pkg-config --cflags --libs opencv4)"
ARCH_FLAGS=""
if [ "$(uname -m)" = "aarch64" ]; then
    ARCH_FLAGS="-march=armv8-a -mtune=cortex-a53"
fi
g++ -std=c++17 -O3 $ARCH_FLAGS -fno-math-errno -Wall -Wextra "$SRC" -o "$TARGET" "${OPENCV_FLAGS[@]}" -pthread ${EXTRA:-}
echo "Built: $TARGET"
