#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
out="$root/build/race-check"
mkdir -p "$out"
cd "$root"
ccflags=(-std=c99 -Wall -Wextra -Werror -I Tests/stubs -I CODE)
core=(CODE/Task_Fsm.c CODE/Pid.c CODE/Proto_Bluetooth.c)
cc "${ccflags[@]}" -DCAR_FAULT_STOP_ENABLE=1 Tests/test_car_core.c "${core[@]}" -lm -o "$out/core"
cc "${ccflags[@]}" Tests/test_car_fault_log.c "${core[@]}" -lm -o "$out/fault_log"
cc "${ccflags[@]}" Tests/test_car_pid.c CODE/Pid.c -lm -o "$out/pid"
cc "${ccflags[@]}" Tests/test_car_vision.c CODE/Proto_Vision.c -lm -o "$out/link"
cc "${ccflags[@]}" -DTRACK_YELLOW_BYPASS_ENABLE=1 Tests/test_car_race.c CODE/Track_Fsm.c CODE/Sudoku.c "${core[@]}" -lm -o "$out/race"
cc "${ccflags[@]}" -DPID_STORAGE_WITH_FLASH=0 Tests/test_car_menu.c CODE/Menu_Task.c CODE/Pid_Storage.c "${core[@]}" -lm -o "$out/menu"
cc "${ccflags[@]}" -DPID_STORAGE_WITH_FLASH=0 Tests/test_car_params.c CODE/Pid_Storage.c "${core[@]}" -lm -o "$out/params"
cc "${ccflags[@]}" Tests/test_car_sudoku.c CODE/Sudoku.c -lm -o "$out/sudoku_test"
for t in core fault_log pid link race menu params sudoku_test; do "$out/$t"; done
cd vision_inspection/vision
read -ra flags <<< "$(pkg-config --cflags --libs opencv4)"
build_one() {
    local src="$1.cpp"
    local extra=()
    if [[ "$1" != "main" ]]; then
        src="../tests/$1.cpp"
    fi
    if [[ "$1" == test_race_camera ]]; then
        extra=(-I "$root/CODE" "$out/receiver.o" "$out/mission.o" "$out/sudoku.o" -lutil)
    fi
    g++ -O2 -std=c++17 -Wall -Wextra -I . "$src" -o "$out/$1" "${extra[@]}" "${flags[@]}" -pthread
}
cc -std=c99 -I "$root/CODE" -c "$root/CODE/Proto_Vision.c" -o "$out/receiver.o"
cc -std=c99 -I "$root/CODE" -c "$root/CODE/Track_Fsm.c" -o "$out/mission.o"
cc -std=c99 -I "$root/CODE" -c "$root/CODE/Sudoku.c" -o "$out/sudoku.o"
pids=()
for t in main test_frontend test_gap test_obstacles test_obstacle_task test_vision_link test_sudoku; do
    build_one "$t" &
    pids+=("$!")
    if (( ${#pids[@]} == 2 )); then
        for pid in "${pids[@]}"; do wait "$pid"; done
        pids=()
    fi
done
for pid in "${pids[@]}"; do wait "$pid"; done
for t in test_frontend test_gap test_obstacles test_obstacle_task test_vision_link test_sudoku; do "$out/$t"; done
"$out/main" --video ../tests/test_fixtures/sequence.avi
