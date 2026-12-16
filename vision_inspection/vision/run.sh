#!/usr/bin/env bash
# 一键启动视觉巡线：不依赖当前目录、不硬编码相机节点；曝光/增益由 ./vision
# 直接按 V4L2 control ID 设置并回读校验。
# 用法：
#   bash run.sh                                # 前台运行（程序内部已忽略 SIGHUP/SIGPIPE）
#   bash run.sh --bg                           # 推荐实车！彻底脱离 SSH/WiFi/电脑休眠，后台守护运行，日志写 /tmp/vision.log
#   bash run.sh --stop                         # 停止后台守护与 vision 进程
#   bash run.sh --log                          # 实时查看 /tmp/vision.log 输出（Ctrl-C 只退出看日志，不停视觉！）
#   CAM=/dev/video1 VISION_UART=/dev/ttyS5 bash run.sh --bg
#   VISION_TCP=0 bash run.sh --bg              # 关闭 --tcp，省 CPU、提高实际 FPS
set -u

# 脚本所在目录就是 vision 可执行文件目录；从任何目录调用都成立。
cd -- "$(dirname -- "$0")" || exit 1

PID_FILE="/tmp/vision_guard.pid"
LOG_FILE="/tmp/vision.log"
BG_MODE="${VISION_BG:-0}"
for arg in "$@"; do
    case "$arg" in
        --bg|--daemon) BG_MODE=1 ;;
        --log)
            echo "[run] tail -f $LOG_FILE (Ctrl-C 仅退出看日志，不会停掉 ./vision)"
            exec tail -n 60 -f "$LOG_FILE"
            ;;
        --stop)
            if [[ -f "$PID_FILE" ]]; then
                OLD_GUARD="$(cat "$PID_FILE" 2>/dev/null || true)"
                [[ -n "$OLD_GUARD" ]] && kill -9 "$OLD_GUARD" 2>/dev/null || true
                rm -f "$PID_FILE"
            fi
            pkill -TERM -x vision 2>/dev/null || true
            sleep 0.3
            pkill -9 -x vision 2>/dev/null || true
            echo "[run] 已停止后台守护与 ./vision"
            exit 0
            ;;
    esac
done

# 先停掉上一轮守护与 vision，释放相机，也避免重编译时覆盖正在执行的二进制。
if [[ -f "$PID_FILE" ]]; then
    OLD_GUARD="$(cat "$PID_FILE" 2>/dev/null || true)"
    [[ -n "$OLD_GUARD" ]] && kill -9 "$OLD_GUARD" 2>/dev/null || true
    rm -f "$PID_FILE"
fi
pkill -9 -x vision 2>/dev/null || true
sleep 0.3
if pgrep -x vision >/dev/null 2>&1; then
    echo "[run] 仍有 vision 进程在运行（可能是 sudo 启动的）；先执行 sudo pkill -9 -x vision" >&2
    exit 1
fi

# 源码比二进制新时自动重编译，避免改了 main.cpp 却还在跑旧二进制。
# 不想每次检查/编译可设 VISION_NO_BUILD=1；强制重编译设 VISION_FORCE_BUILD=1。
if [[ "${VISION_NO_BUILD:-0}" != "1" ]]; then
    NEED_BUILD=0
    if [[ "${VISION_FORCE_BUILD:-0}" == "1" ]]; then
        NEED_BUILD=1
    elif [[ ! -x ./vision ]]; then
        NEED_BUILD=1
    elif find . -maxdepth 1 \( -name '*.cpp' -o -name '*.hpp' \) -newer ./vision -print -quit \
         | grep -q .; then
        NEED_BUILD=1
    fi
    if [[ "$NEED_BUILD" == "1" ]]; then
        echo "[run] ./vision 缺失或源码更新，执行 build.sh vision ..."
        bash ./build.sh vision || exit 1
    fi
fi
if [[ ! -x ./vision ]]; then
    echo "[run] ./vision 不存在；请先在香橙派上执行 bash build.sh vision" >&2
    exit 1
fi

# ---- 相机节点自动选择 -------------------------------------------------------
# 优先选支持 MJPG + 640x480 的 /dev/videoN；/dev/video1 常常只是 UVC metadata。
find_camera() {
    local dev
    for dev in /dev/video*; do
        [[ -e "$dev" ]] || continue
        if v4l2-ctl -d "$dev" --list-formats-ext 2>/dev/null | grep -q 'MJPG' &&
           v4l2-ctl -d "$dev" --list-formats-ext 2>/dev/null | grep -q '640x480'; then
            echo "$dev"
            return 0
        fi
    done
    for dev in /dev/video*; do
        [[ -e "$dev" ]] || continue
        if v4l2-ctl -d "$dev" --list-formats-ext >/dev/null 2>&1; then
            echo "$dev"
            return 0
        fi
    done
    return 1
}

CAM="${CAM:-}"
if [[ -z "$CAM" ]]; then
    if command -v v4l2-ctl >/dev/null 2>&1; then
        CAM="$(find_camera)" || {
            echo "[run] 找不到可用的 /dev/video* 相机；用 CAM=/dev/videoN 指定。" >&2
            exit 1
        }
    else
        # 没装 v4l2-utils 时退回最常见的节点；曝光由程序按 CID 设置。
        CAM="/dev/video0"
    fi
fi
if [[ ! -e "$CAM" ]]; then
    echo "[run] 相机节点不存在：$CAM" >&2
    exit 1
fi
IDX="${CAM#/dev/video}"
if [[ "$IDX" == "$CAM" ]]; then
    echo "[run] 相机必须是 /dev/videoN 形式：$CAM" >&2
    exit 1
fi

# 与原启动块一致：退出（含 Ctrl-C）时把相机恢复成自动曝光。
# 想保留手动 10 ms，设 CAM_RESTORE_AUTO=0。
CAM_RESTORE_AUTO="${CAM_RESTORE_AUTO:-1}"
restore_camera_auto() {
    if [[ "$CAM_RESTORE_AUTO" == "1" ]] && command -v v4l2-ctl >/dev/null 2>&1; then
        # 3=Aperture Priority（大多数 UVC 的自动）；个别驱动只有 0=Auto。
        v4l2-ctl -d "$CAM" -c 0x009a0901=3 >/dev/null 2>&1 ||
            v4l2-ctl -d "$CAM" -c 0x009a0901=0 >/dev/null 2>&1 || true
    fi
}
trap restore_camera_auto EXIT INT TERM

# ---- 启动 -------------------------------------------------------------------
# 曝光/增益不再由 v4l2-ctl 按“控制项名字”设置，而是由 ./vision 打开相机后
# 直接按 V4L2 control ID 写入并回读校验；因此 auto_exposure/exposure_auto、
# exposure_time_absolute/exposure_absolute 的名字差异不会再有影响。
VISION_UART="${VISION_UART:-/dev/ttyS5}"
VISION_TCP="${VISION_TCP:-1}"
CAM_EXPOSURE="${CAM_EXPOSURE:-100}"   # 0=自动曝光；>0=手动快门，单位 0.1ms（UVC）
CAM_GAIN="${CAM_GAIN:-6}"             # -1=不改驱动增益
CAM_DELAY_MS="${CAM_DELAY_MS:-0}"     # 相机曝光→到达延迟标定值，ms；0=只按帧到达时刻算 AGE
if [[ ! "$CAM_EXPOSURE" =~ ^[0-9]+$ ]]; then
    echo "[run] CAM_EXPOSURE 必须是非负整数：$CAM_EXPOSURE" >&2
    exit 1
fi
if [[ ! "$CAM_GAIN" =~ ^-?[0-9]+$ ]]; then
    echo "[run] CAM_GAIN 必须是整数（-1=不改）：$CAM_GAIN" >&2
    exit 1
fi

VISION_OPENCV_THREADS="${VISION_OPENCV_THREADS:-1}"
VISION_OBSTACLE_EVERY="${VISION_OBSTACLE_EVERY:-2}"
VISION_SUDOKU="${VISION_SUDOKU:-1}"
VISION_MPC="${VISION_MPC:-1}"
VISION_LOOKAHEAD="${VISION_LOOKAHEAD:-200}"
VISION_RING_LOOKAHEAD="${VISION_RING_LOOKAHEAD:-105}"

ARGS=(
    --camera "$IDX"
    --camera-mjpg --camera-fps 60
    --camera-exposure "$CAM_EXPOSURE"
    --camera-delay-ms "$CAM_DELAY_MS"
    --mode hsv
    --single-edge-trusted --single-edge-arc-extend
    --publish-curvature --obstacle
    --obstacle-every "$VISION_OBSTACLE_EVERY"
    --vision-uart "$VISION_UART"
    --vehicle-point 315 510
    --lookahead "$VISION_LOOKAHEAD" --ring-lookahead "$VISION_RING_LOOKAHEAD"
    --status
)
if [[ "$VISION_OPENCV_THREADS" -gt 0 ]]; then
    ARGS+=(--opencv-threads "$VISION_OPENCV_THREADS")
fi
if [[ "$VISION_SUDOKU" == "1" ]]; then
    ARGS+=(--sudoku --sudoku-every 2)
fi
if [[ "$VISION_MPC" == "1" ]]; then
    ARGS+=(--mpc)
else
    ARGS+=(--no-mpc)
fi
if [[ "$CAM_GAIN" -ge 0 ]]; then
    ARGS+=(--camera-gain "$CAM_GAIN")
fi
if [[ "$VISION_TCP" == "1" ]]; then
    ARGS+=(--tcp)
fi

echo "[run] camera=$CAM index=$IDX exposure=$CAM_EXPOSURE gain=$CAM_GAIN delay_ms=$CAM_DELAY_MS uart=$VISION_UART tcp=$VISION_TCP bg=$BG_MODE"
if [[ "$BG_MODE" == "1" ]]; then
    # 彻底脱离 SSH 会话与控制终端：即使电脑休眠、合盖、WiFi 断开，香橙派仍持续跑图，
    # 且若 ./vision 意外退出会在 0.5 s 后自动拉起并保留完整日志到 /tmp/vision.log。
    trap - EXIT INT TERM
    setsid nohup bash -c '
        trap "pkill -TERM -x vision 2>/dev/null || true; exit 0" TERM INT
        while true; do
            echo "[guard $(date +%H:%M:%S)] starting ./vision ..."
            ./vision "$@"
            rc=$?
            echo "[guard $(date +%H:%M:%S)] ./vision exited with code=$rc; restarting in 0.5s ..."
            sleep 0.5
        done
    ' _ "${ARGS[@]}" >"$LOG_FILE" 2>&1 < /dev/null &
    GUARD_PID=$!
    echo "$GUARD_PID" > "$PID_FILE"
    sleep 0.8
    if pgrep -x vision >/dev/null 2>&1; then
        echo "[run] ./vision 已在后台独立守护启动（guard_pid=$GUARD_PID），电脑休眠/断 WiFi/关 SSH 均不会断联！"
        echo "[run] 查看日志：bash run.sh --log   |   停止视觉：bash run.sh --stop"
    else
        echo "[run] 后台启动失败，最近日志如下：" >&2
        tail -n 30 "$LOG_FILE" >&2 || true
        exit 1
    fi
else
    echo "[run] ./vision will write V4L2 control IDs and verify readback; check the [camera] lines below"
    echo "[run] 提示：实车跑图推荐使用 bash run.sh --bg 彻底脱离 SSH/WiFi/电脑休眠！"
    ./vision "${ARGS[@]}"
fi
