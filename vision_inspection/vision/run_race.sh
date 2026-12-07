#!/usr/bin/env bash
# 正式跑一键启动：
#   1) 先杀掉其他所有 vision 实例，避免 /dev/video0 和 /dev/ttyS3 被占用；
#   2) 设置自动曝光（auto_exposure=3）；
#   3) 退出/ Ctrl-C 时通过 trap 回调自动曝光，避免相机停留在手动/异常曝光；
#   4) 启动 60 fps 实车命令（--vehicle-point 285 510 --lookahead 130）。
set -euo pipefail
cd "$(dirname "$0")"

CAM=/dev/video0

# 1. 终止其他所有 vision 实例
sudo pkill -9 -x vision 2>/dev/null || true
sleep 0.5
if sudo fuser -v "$CAM" 2>&1 | grep -q vision; then
  echo "[run_race] $CAM 仍被 vision 占用：" >&2
  sudo fuser -v "$CAM" >&2 || true
  exit 1
fi

# 2. 自动曝光
v4l2-ctl -d "$CAM" -c auto_exposure=3 || true

# 3. 自动曝光回调：无论正常退出还是 Ctrl-C / TERM，都把驱动恢复为自动曝光
restore_auto_exposure() {
  v4l2-ctl -d "$CAM" -c auto_exposure=3 >/dev/null 2>&1 || true
}
trap restore_auto_exposure EXIT INT TERM

# 4. 启动
sudo nice -n -10 ./vision \
  --camera 0 --camera-mjpg --camera-fps 60 \
  --mode hsv --single-edge-trusted --single-edge-arc-extend \
  --publish-curvature --obstacle --yellow-bezier-steer \
  --sudoku --sudoku-every 2 \
  --vision-uart /dev/ttyS3 \
  --vehicle-point 285 510 --lookahead 130 \
  --status
