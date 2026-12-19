#include <opencv2/opencv.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include "track_config.hpp"
#include "bird_view.hpp"
#include "vision_link.hpp"
#include "img_handle.hpp"
#include "gap_state.hpp"
#include "obstacle_task.hpp"
#include "vision_serial.hpp"
#include "ring_motion.hpp"
#include "sudoku_reader.hpp"
#include "frame_freshness.hpp"
#include "final_task.hpp"
#include "post_debug.hpp"
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <optional>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>
#ifdef __linux__
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace {
volatile std::sig_atomic_t g_stopRequested = 0;
void onTerminateSignal(int) { g_stopRequested = 1; }
} // namespace

#ifdef __linux__
namespace {

// V4L2 控制项一律按 control ID 操作，不依赖驱动导出的名字：不同内核/驱动会
// 把同一个 CID 显示成 auto_exposure 或 exposure_auto、exposure_time_absolute
// 或 exposure_absolute。每次写入后回读校验，失败时打印 errno 和菜单项，
// 避免出现“v4l2-ctl 没报错，但曝光其实没变”的情况。
struct V4l2Ctrl {
    bool present = false;
    std::uint32_t id = 0;
    std::string name;
    std::uint32_t type = 0;
    std::uint32_t flags = 0;
    int minimum = 0;
    int maximum = 0;
    int step = 1;
    int defaultValue = 0;
    int value = 0;
};

bool v4l2GetCtrl(int fd, const V4l2Ctrl& ctrl, int& value) {
    if (!ctrl.present) return false;
    v4l2_control c{};
    c.id = ctrl.id;
    if (::ioctl(fd, VIDIOC_G_CTRL, &c) != 0) return false;
    value = c.value;
    return true;
}

bool v4l2QueryCtrl(int fd, std::uint32_t id, V4l2Ctrl& ctrl) {
    ctrl = V4l2Ctrl{};
    v4l2_queryctrl q{};
    q.id = id;
    if (::ioctl(fd, VIDIOC_QUERYCTRL, &q) != 0) return false;
    if (q.flags & V4L2_CTRL_FLAG_DISABLED) return false;
    ctrl.present = true;
    ctrl.id = id;
    ctrl.name = reinterpret_cast<const char*>(q.name);
    ctrl.type = q.type;
    ctrl.flags = q.flags;
    ctrl.minimum = q.minimum;
    ctrl.maximum = q.maximum;
    ctrl.step = q.step > 0 ? q.step : 1;
    ctrl.defaultValue = q.default_value;
    v4l2GetCtrl(fd, ctrl, ctrl.value);
    return true;
}

int v4l2ClampValue(const V4l2Ctrl& ctrl, int requested) {
    // 菜单项的值是离散标签，不是连续量：不能把“Aperture Priority(3)”夹到
    // 只有两项菜单的 max(1) 上，否则会把“自动”写成“手动”还误报成功。
    if (ctrl.type == V4L2_CTRL_TYPE_MENU ||
        ctrl.type == V4L2_CTRL_TYPE_INTEGER_MENU) {
        return requested;
    }
    int value = requested;
    if (value < ctrl.minimum) value = ctrl.minimum;
    if (value > ctrl.maximum) value = ctrl.maximum;
    if (ctrl.step > 1) {
        const int offset = value - ctrl.minimum;
        value = ctrl.minimum + (offset / ctrl.step) * ctrl.step;
    }
    return value;
}

std::string v4l2MenuText(int fd, const V4l2Ctrl& ctrl) {
    if (ctrl.type != V4L2_CTRL_TYPE_MENU &&
        ctrl.type != V4L2_CTRL_TYPE_INTEGER_MENU) {
        return {};
    }
    std::ostringstream out;
    for (int i = ctrl.minimum; i <= ctrl.maximum; ++i) {
        v4l2_querymenu menu{};
        menu.id = ctrl.id;
        menu.index = static_cast<std::uint32_t>(i);
        if (::ioctl(fd, VIDIOC_QUERYMENU, &menu) != 0) continue;
        if (ctrl.type == V4L2_CTRL_TYPE_MENU) {
            out << i << '=' << reinterpret_cast<const char*>(menu.name) << ' ';
        } else {
            out << i << '=' << static_cast<long long>(menu.value) << ' ';
        }
    }
    return out.str();
}

struct V4l2SetResult {
    bool ok = false;
    int applied = 0;
    std::string error;
};

V4l2SetResult v4l2SetCtrlVerified(int fd, V4l2Ctrl& ctrl, int requested) {
    V4l2SetResult result;
    if (!ctrl.present) {
        result.error = "control not present";
        return result;
    }
    const int target = v4l2ClampValue(ctrl, requested);
    if (target != requested) {
        std::cerr << "[camera] " << ctrl.name << ": requested " << requested
                  << ", clamped to " << target << " (range " << ctrl.minimum
                  << ".." << ctrl.maximum << " step " << ctrl.step << ")\n";
    }
    v4l2_control c{};
    c.id = ctrl.id;
    c.value = target;
    int rc = ::ioctl(fd, VIDIOC_S_CTRL, &c);
    if (rc != 0 && (errno == EAGAIN || errno == EBUSY || errno == EIO)) {
        // 部分 UVC 摄像头刚重新枚举/刚切手动曝光时需要短暂稳定窗口。
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        rc = ::ioctl(fd, VIDIOC_S_CTRL, &c);
    }
    if (rc != 0) {
        const int err = errno;
        // OpenCV 可能已经通过自己的 fd 写成功；此 fd 的 S_CTRL 被 EBUSY 拒绝时，
        // 只要回读到目标值就按成功处理，避免误报。
        int current = 0;
        if (v4l2GetCtrl(fd, ctrl, current) && current == target) {
            ctrl.value = current;
            result.applied = current;
            result.ok = true;
            return result;
        }
        result.error = "VIDIOC_S_CTRL errno=" + std::to_string(err) +
                       " (" + std::strerror(err) + ")";
        return result;
    }
    int readback = 0;
    if (!v4l2GetCtrl(fd, ctrl, readback)) {
        result.error = "write accepted but readback failed";
        return result;
    }
    ctrl.value = readback;
    result.applied = readback;
    if (readback != target) {
        result.error = "requested " + std::to_string(target) +
                       " but readback " + std::to_string(readback);
        return result;
    }
    result.ok = true;
    return result;
}

void v4l2Report(int fd, const char* what, const V4l2Ctrl& ctrl,
                const V4l2SetResult& result) {
    if (result.ok) {
        std::cerr << "[camera] " << what << ": " << ctrl.name << '=' << result.applied
                  << " (range " << ctrl.minimum << ".." << ctrl.maximum;
        if (ctrl.step > 1) std::cerr << " step " << ctrl.step;
        std::cerr << ")\n";
        return;
    }
    std::cerr << "[camera] " << what << " FAILED: " << ctrl.name << ": "
              << result.error << " (range " << ctrl.minimum << ".." << ctrl.maximum
              << " step " << ctrl.step << " current " << ctrl.value << ")\n";
    const std::string menu = v4l2MenuText(fd, ctrl);
    if (!menu.empty()) std::cerr << "[camera]   menu: " << menu << '\n';
}

struct V4l2ControlSnapshot {
    bool captured = false;
    bool hasAutoExposure = false;
    int autoExposure = 0;
    bool hasDynamicFramerate = false;
    int dynamicFramerate = 0;
    bool hasExposureAbs = false;
    int exposureAbs = 0;
    bool hasExposure = false;
    int exposure = 0;
    bool hasGain = false;
    int gain = 0;
};

V4l2ControlSnapshot readV4l2Controls(int cameraIndex) {
    V4l2ControlSnapshot snap;
    const std::string dev = "/dev/video" + std::to_string(cameraIndex);
    const int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) return snap;
    V4l2Ctrl ctrl;
#ifdef V4L2_CID_EXPOSURE_AUTO
    if (v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_AUTO, ctrl)) {
        snap.hasAutoExposure = true;
        snap.autoExposure = ctrl.value;
    }
#endif
#ifdef V4L2_CID_EXPOSURE_AUTO_PRIORITY
    if (v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_AUTO_PRIORITY, ctrl)) {
        snap.hasDynamicFramerate = true;
        snap.dynamicFramerate = ctrl.value;
    }
#endif
#ifdef V4L2_CID_EXPOSURE_ABSOLUTE
    if (v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_ABSOLUTE, ctrl)) {
        snap.hasExposureAbs = true;
        snap.exposureAbs = ctrl.value;
    }
#endif
#ifdef V4L2_CID_EXPOSURE
    if (v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE, ctrl)) {
        snap.hasExposure = true;
        snap.exposure = ctrl.value;
    }
#endif
#ifdef V4L2_CID_GAIN
    if (v4l2QueryCtrl(fd, V4L2_CID_GAIN, ctrl)) {
        snap.hasGain = true;
        snap.gain = ctrl.value;
    }
#endif
    snap.captured = snap.hasAutoExposure || snap.hasDynamicFramerate ||
                    snap.hasExposureAbs || snap.hasExposure || snap.hasGain;
    ::close(fd);
    return snap;
}

struct V4l2ApplyResult {
    bool attempted = false;
    bool ok = true;
    int autoExposure = -1;
    int exposure = -1;
    int gain = -1;
    int dynamicFramerate = -1;
};

V4l2ApplyResult applyV4l2Controls(int cameraIndex, const V4l2ControlSnapshot& req) {
    V4l2ApplyResult result;
    if (!req.captured) return result;
    const std::string dev = "/dev/video" + std::to_string(cameraIndex);
    const int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        const int err = errno;
        result.attempted = true;
        result.ok = false;
        std::cerr << "[camera] v4l2 open " << dev << " failed: errno=" << err
                  << " (" << std::strerror(err) << ")\n";
        return result;
    }
    result.attempted = true;

    V4l2Ctrl autoExp, dynFps, expAbs, expRel, gain;
#ifdef V4L2_CID_EXPOSURE_AUTO
    v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_AUTO, autoExp);
#endif
#ifdef V4L2_CID_EXPOSURE_AUTO_PRIORITY
    v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_AUTO_PRIORITY, dynFps);
#endif
#ifdef V4L2_CID_EXPOSURE_ABSOLUTE
    v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_ABSOLUTE, expAbs);
#endif
#ifdef V4L2_CID_EXPOSURE
    v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE, expRel);
#endif
#ifdef V4L2_CID_GAIN
    v4l2QueryCtrl(fd, V4L2_CID_GAIN, gain);
#endif

    // 先关动态降帧，再切手动/自动曝光，最后写快门与增益；每一步都回读。
    const bool dynRequested = req.hasDynamicFramerate;
    const bool dynAvailable = dynFps.present;
    bool dynOk = false;
    if (dynRequested) {
        if (!dynFps.present) {
            std::cerr << "[camera] dynamic framerate control not supported; cannot force it off\n";
            result.ok = false;
        } else {
            const auto set = v4l2SetCtrlVerified(fd, dynFps, req.dynamicFramerate);
            if (set.ok) {
                v4l2Report(fd, "exposure_dynamic_framerate", dynFps, set);
                dynOk = true;
                result.dynamicFramerate = set.applied;
            }
            // 失败不在这里判死：某些相机只在手动/自动模式切换后才允许写该项，
            // 下面会在模式切换完成后再重试并统一报告。
        }
    }

    if (req.hasAutoExposure) {
        if (!autoExp.present) {
            const bool manualRequested =
                req.autoExposure == static_cast<int>(V4L2_EXPOSURE_MANUAL);
            // 有些相机只暴露曝光时间、不暴露 auto_exposure；手动请求仍可写绝对曝光。
            if (!(manualRequested && (expAbs.present || expRel.present))) {
                std::cerr << "[camera] auto exposure control not supported; cannot switch mode\n";
                result.ok = false;
            }
        } else {
            int target = req.autoExposure;
            auto set = v4l2SetCtrlVerified(fd, autoExp, target);
            if (!set.ok && target == static_cast<int>(V4L2_EXPOSURE_APERTURE_PRIORITY)) {
                // 有些驱动只暴露 Auto Mode(0) 或 Shutter Priority(2)，没有 Aperture Priority(3)。
                for (const int candidate : {static_cast<int>(V4L2_EXPOSURE_AUTO),
                                            static_cast<int>(V4L2_EXPOSURE_SHUTTER_PRIORITY)}) {
                    set = v4l2SetCtrlVerified(fd, autoExp, candidate);
                    if (set.ok) break;
                }
            }
            v4l2Report(fd, "auto_exposure", autoExp, set);
            if (set.ok) result.autoExposure = set.applied; else result.ok = false;
        }
    }

    // 切换曝光模式后，部分驱动才把曝光时间控制项从 inactive/disabled 变为可写；
    // 重新查询一次，避免把“暂时不可用”误判成“不存在”。
    if (!expAbs.present) {
#ifdef V4L2_CID_EXPOSURE_ABSOLUTE
        v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE_ABSOLUTE, expAbs);
#endif
    }
    if (!expRel.present) {
#ifdef V4L2_CID_EXPOSURE
        v4l2QueryCtrl(fd, V4L2_CID_EXPOSURE, expRel);
#endif
    }

    const bool manualMode = autoExp.present &&
        autoExp.value == static_cast<int>(V4L2_EXPOSURE_MANUAL);
    if (req.hasExposureAbs) {
        if (!autoExp.present || manualMode) {
            if (expAbs.present) {
                const auto set = v4l2SetCtrlVerified(fd, expAbs, req.exposureAbs);
                v4l2Report(fd, "exposure_time_absolute", expAbs, set);
                if (set.ok) result.exposure = set.applied; else result.ok = false;
            } else if (expRel.present) {
                std::cerr << "[camera] exposure_time_absolute absent; falling back to "
                             "V4L2_CID_EXPOSURE (driver-specific unit)\n";
                const auto set = v4l2SetCtrlVerified(fd, expRel, req.exposureAbs);
                v4l2Report(fd, "exposure", expRel, set);
                if (set.ok) result.exposure = set.applied; else result.ok = false;
            } else {
                std::cerr << "[camera] manual exposure requested, but this camera exposes "
                             "neither exposure_time_absolute nor exposure\n";
                result.ok = false;
            }
        } else {
            std::cerr << "[camera] cannot set exposure_time_absolute while auto exposure "
                         "is still active (auto_exposure=" << autoExp.value << ")\n";
            result.ok = false;
        }
    } else if (req.hasExposure) {
        if (expRel.present) {
            const auto set = v4l2SetCtrlVerified(fd, expRel, req.exposure);
            v4l2Report(fd, "exposure", expRel, set);
            if (set.ok) result.exposure = set.applied; else result.ok = false;
        } else {
            std::cerr << "[camera] exposure control not supported\n";
            result.ok = false;
        }
    }

    if (req.hasGain) {
        if (!gain.present) {
            std::cerr << "[camera] gain control not supported; cannot set --camera-gain\n";
            result.ok = false;
        } else {
            const auto set = v4l2SetCtrlVerified(fd, gain, req.gain);
            v4l2Report(fd, "gain", gain, set);
            if (set.ok) result.gain = set.applied; else result.ok = false;
        }
    }

    // 切换模式后重试/确认动态降帧：自动曝光模式必须在切回后再写一次，
    // 手动模式则在第一次写失败时补一次。只有最终仍失败才判错。
    if (dynRequested && dynAvailable &&
        (!dynOk || (autoExp.present &&
                    autoExp.value != static_cast<int>(V4L2_EXPOSURE_MANUAL)))) {
        const auto set = v4l2SetCtrlVerified(fd, dynFps, req.dynamicFramerate);
        v4l2Report(fd, dynOk ? "exposure_dynamic_framerate (auto confirm)"
                             : "exposure_dynamic_framerate (retry)", dynFps, set);
        dynOk = set.ok;
        if (set.ok) result.dynamicFramerate = set.applied;
    }
    if (dynRequested && dynAvailable && !dynOk) result.ok = false;
    ::close(fd);
    return result;
}

} // namespace
#endif

// 命令行参数：选择图像/视频/摄像头输入、前端模式、日志目录和显示方式。
struct Arguments {
    std::string source, path, output, configPath, visionUart, sudokuDump;
    TrackMode mode = TrackMode::Hsv;
    cv::Point2f vehiclePoint{config::kVehicleX, config::kVehicleY};
    float lookaheadPx = config::kLookahead; // --lookahead 覆盖；单位鸟瞰像素。
    float ringLookaheadPx = 95.f; // --ring-lookahead 覆盖；环岛进/跑/出专用近预瞄，防弦割内切。
    float ringEntryLeadMs = 65.f; // --ring-entry-lead-ms 覆盖；入环提前量（ms）。
    float ringBezierHandleRatio = 0.34f; // --ring-bezier-handle 覆盖；环岛双边贝塞尔控制柄比例。
    float ringExitHandoffM = 0.20f; // --ring-exit-handoff-m 覆盖；出环交接距离（m）。
    float cameraDelayMs = 0.f; // --camera-delay-ms：相机曝光到到达延迟标定值（ms），用于曝光时刻与到达时刻分离记录。
    int obstacleEvery = 1; // --obstacle-every：路障检测帧间隔，>1 时按跳帧省算力。
    bool enableObstacle = false; // 路障检测默认关闭；--obstacle 打开。
    bool yellowBezierSteer = false; // --yellow-bezier-steer：视觉直接用三阶贝塞尔绕障中线输出曲率（离线/回放用）。
    bool forceYellowBezierSteer = false; // --force-yellow-bezier-steer：实车 UART 模式强制视觉绕障（仅当 F407 关闭绕障时使用）。
    bool tcp = false, show = false, sendHello = false, status = false;
    bool publishCurvature = false; // 显式开启曲率观测，默认关闭。
    bool publishPose = true; // 开启曲率上报时，默认同时发道路横偏 (bit0)、航向 (bit1) 与赛道曲率 (bit5, TYPE=1 v2)。
    bool enableMpc = true; // Step 2 默认开启 10 步盲区记忆约束 LTV-MPC（--no-mpc 可切回 Step 1 Frenet LQR）。
    float mpcInnerCorridorM = 0.045f; // --mpc-inner-corridor M：环岛内侧安全走廊硬上限（米）。
    bool singleEdgePreview = false; // 显式允许普通赛道单边内推，仅作本地预瞄。
    // 单边推算曲率按“实测”发布（不带 bit4）。控制端将不再对它做 200 ms 衰减兜底，
    // 属于安全语义变更，默认关闭，需与 F407 侧一起确认后再开。
    bool singleEdgeTrusted = false;
    // 单边太短时按末端圆弧延长出模拟边线，使快弯里仍能得到预瞄与曲率。
    bool singleEdgeArcExtend = false;
    bool singleEdgeSend = false; // 允许把单边估计按 bit4 上报（控制端按降级曲率处理）。
    bool legacyHello = false; // 仅用于没有 STATUS 反向线的旧部署，人工确认 STOP。
    bool racePreset = false;  // --race：等价于 --publish-curvature + --sudoku。
    // 元素段曲率默认**开启**：控制端没有环岛/十字赛段，元素里唯一的方向来源就是
    // 我们发的曲率；不发的话 200 ms 后控制端会衰减到 0 并把车带直冲出赛道。
    // 只想验证普通赛道时用 --no-publish-elements 关掉。
    bool publishElements = true;
    bool crossFill = true; // 十字补线默认开启；--no-cross-fill 可关闭。
    int maxFrames = 0, saveEvery = 1;
    bool cameraMjpg = false; // 仅显式指定时请求 MJPG，不改变其他摄像头的默认格式。
    int cameraFps = 0; // 0=不请求帧率；>0 时向驱动请求该帧率（不一定被接受）。
    int cameraExposure = 0; // 未指定时不动驱动曝光；指定 0=恢复自动曝光，>0=手动快门（0.1ms）。
    bool cameraExposureSpecified = false; // 是否显式传了 --camera-exposure；未传时保留 v4l2-ctl 设置。
    int cameraGain = -1; // -1=不改驱动默认增益；>=0 时显式设置 V4L2 增益。
    bool cameraProbe = false; // --camera-probe：应用曝光/增益、回读并打印画面亮度后退出。
    bool sudoku = false; // 显式开启数独识别；默认关闭，避免持续占用 CPU。
    int sudokuEvery = 2; // 每 N 帧做一次数独识别（实车 --camera 模式在独立后台核异步执行，不阻塞 60fps 主循迹）。
    int opencvThreads = 0; // 0=OpenCV 默认；>0 时 cv::setNumThreads。Zero 3 上可试 1 降低多线程争用。
};

void usage() {
    std::cout << "Usage: ./vision (--image FILE | --video FILE | --camera INDEX) [options]\n"
        "  --camera-mjpg        explicitly request MJPG after opening a live camera\n"
        "  --camera-fps N       request N fps from the camera driver (0 = leave default)\n"
        "  --camera-exposure N  omitted = keep v4l2 setting; 0 = auto; >0 = manual shutter (0.1ms);\n"
        "                       writes V4L2 CIDs and verifies readback (no control-name dependency)\n"
        "  --camera-gain N      set V4L2 camera gain and verify readback (omit = keep driver value)\n"
        "  --camera-probe       apply exposure/gain, print readback and mean luma, then exit\n"
        "  --opencv-threads N   OpenCV thread count (0 = default; try 1 on Orange Pi Zero 3)\n"
        "  --race               enable curvature, obstacle, sudoku; live camera requests MJPG 60fps (auto-exposure)\n"
        "  --mode hsv|gray       default hsv; gray uses the assessment pipeline\n"
        "  --config FILE         HSV thresholds (otherwise built-in defaults)\n"
        "  --vehicle-point X Y   vehicle reference in bird-view pixels (default 320 513)\n"
        "  --lookahead PX        preview distance in bird-view pixels (default 120)\n"
        "  --ring-lookahead PX   independent preview distance inside roundabouts (default 95)\n"
        "  --ring-entry-lead-ms MS  roundabout entry lead compensation in ms (default 65)\n"
        "  --ring-bezier-handle R   roundabout dual-edge cubic Bezier handle ratio (default 0.34)\n"
        "  --ring-exit-handoff-m M  roundabout exit virtual-edge handoff distance in m (default 0.20)\n"
        "  --camera-delay-ms MS  calibrated camera exposure-to-arrival delay in ms (default 0)\n"
        "  --obstacle-every N    run colour obstacle detection every Nth frame (default off)\n"
        "  --obstacle           enable colour obstacle detection (default OFF)\n"
        "  --no-obstacle        keep colour obstacle detection off\n"
        "  --yellow-bezier-steer        offline/replay cubic-Bezier yellow bypass (ignored in live --vision-uart where F407 IMU+odom bypass owns avoidance)\n"
        "  --force-yellow-bezier-steer  force visual yellow bypass even with --vision-uart (only if F407 built with -DTRACK_YELLOW_BYPASS_ENABLE=0)\n"
        "  --output NEW_DIR      CSV and diagnostic PNGs; directory must not exist\n"
        "  --save-every N        save every Nth frame, default 1 (CSV keeps all)\n"
        "  --max-frames N        stop after N frames, 0 means unlimited\n"
        "  --show               local windows; ESC/q quits, SPACE pauses replay\n"
        "  --tcp                enable original TCP viewer on port 9000\n"
        "  --status             print first frame and periodic vision state in the terminal\n"
        "  --single-edge-preview  HSV only: estimate a local preview from one visible edge\n"
        "  --no-cross-fill      disable extending both edges through a crossroad\n"
        "  --single-edge-send     also publish that estimate as TYPE=1 bit4 (degraded, 0.18 m/s)\n"
        "  --single-edge-trusted  publish single-edge curvature as measured (no bit4, conf 1000)\n"
        "  --single-edge-arc-extend  extrapolate a short single edge along its arc before preview\n"
        "  --sudoku               enable Tag36h11 3x3 tile reading and TYPE=2 sending\n"
        "  --sudoku-every N       run Sudoku recognition every Nth frame, default 2\n"
        "  --sudoku-dump NEW_DIR  save rectified tile, cell and glyph images once per tile\n"
        "  --vision-uart DEV    live camera: send F407 frames on Linux UART (115200)\n"
        "  --hello              legacy fallback: one-shot HELLO without STATUS feedback\n"
        "  --legacy-hello       same as --hello; only for boards without the F407 TX wire\n"
        "  --publish-curvature  opt in to calibrated ordinary-track TYPE=1 curvature\n"
        "  --publish-elements   publish curvature during ring/cross elements (default ON)\n"
        "  --no-publish-elements  block curvature in ring/cross elements (bench only)\n"
        "  --no-pose            disable TYPE=1 v2 road pose (bit0/bit1) and track curvature (bit5)\n"
        "  --mpc / --no-mpc     enable (default on Step 2) or disable 10-step constrained LTV-MPC\n"
        "  --mpc-inner-corridor M  roundabout inner-side hard corridor bound in meters (default 0.045)\n"
        "No actuator commands are transmitted. Inputs must be 640x480.\n";
}

int integer(const std::string& text, const char* option, int minimum) {
    std::size_t used = 0;
    int n = std::stoi(text, &used);
    if (used != text.size() || n < minimum) throw std::invalid_argument(std::string("Invalid ") + option);
    return n;
}

// 允许参考点在画布之外，但拒绝非有限数及明显错误的像素量级。
float vehicleCoordinate(const std::string& text) {
    std::size_t used = 0;
    const float n = std::stof(text, &used);
    if (used != text.size() || !std::isfinite(n) || std::abs(n) > 10000.f)
        throw std::invalid_argument("Invalid --vehicle-point coordinate (bird-view pixels)");
    return n;
}

// 启动阶段：解析并检查命令行参数，避免输入源、阈值文件或输出路径无效时
// 程序运行到一半才失败。
Arguments parse(int argc, char** argv) {
    Arguments a;
    std::optional<int> requestedFps;
    for (int i = 1; i < argc; ++i) {
        const std::string key = argv[i];
        auto value = [&]() -> std::string {
            if (++i >= argc) throw std::invalid_argument("Missing value: " + key);
            return argv[i];
        };
        if (key == "--image" || key == "--video" || key == "--camera") {
            if (!a.source.empty()) throw std::invalid_argument("Choose exactly one input source");
            a.source = key; a.path = value();
        } else if (key == "--camera-mjpg") a.cameraMjpg = true;
        else if (key == "--camera-fps") requestedFps = integer(value(), "--camera-fps", 0);
        else if (key == "--camera-exposure") {
            a.cameraExposure = integer(value(), "--camera-exposure", 0);
            a.cameraExposureSpecified = true;
        }
        else if (key == "--camera-gain") a.cameraGain = integer(value(), "--camera-gain", 0);
        else if (key == "--camera-probe") a.cameraProbe = true;
        else if (key == "--opencv-threads") a.opencvThreads = integer(value(), "--opencv-threads", 0);
        else if (key == "--mode") {
            const auto v = value();
            if (v != "hsv" && v != "gray") throw std::invalid_argument("Mode must be hsv or gray");
            a.mode = v == "hsv" ? TrackMode::Hsv : TrackMode::Gray;
        } else if (key == "--config") a.configPath = value();
        else if (key == "--vehicle-point") {
            const float x = vehicleCoordinate(value());
            const float y = vehicleCoordinate(value());
            a.vehiclePoint = {x, y};
        }
        else if (key == "--lookahead") {
            const float px = vehicleCoordinate(value());
            if (!(px > 0.f && px <= 1000.f))
                throw std::invalid_argument("--lookahead must be within (0, 1000] bird-view pixels");
            a.lookaheadPx = px;
        }
        else if (key == "--ring-lookahead") {
            const float px = vehicleCoordinate(value());
            if (!(px > 0.f && px <= 1000.f))
                throw std::invalid_argument("--ring-lookahead must be within (0, 1000] bird-view pixels");
            a.ringLookaheadPx = px;
        }
        else if (key == "--ring-entry-lead-ms") {
            const float v = vehicleCoordinate(value());
            if (!(v >= 0.f && v <= 200.f))
                throw std::invalid_argument("--ring-entry-lead-ms must be within [0, 200]");
            a.ringEntryLeadMs = v;
        }
        else if (key == "--ring-bezier-handle") {
            const float v = vehicleCoordinate(value());
            if (!(v >= 0.10f && v <= 0.60f))
                throw std::invalid_argument("--ring-bezier-handle must be within [0.10, 0.60]");
            a.ringBezierHandleRatio = v;
        }
        else if (key == "--ring-exit-handoff-m") {
            const float v = vehicleCoordinate(value());
            if (!(v >= 0.05f && v <= 0.60f))
                throw std::invalid_argument("--ring-exit-handoff-m must be within [0.05, 0.60]");
            a.ringExitHandoffM = v;
        }
        else if (key == "--camera-delay-ms") {
            const float v = vehicleCoordinate(value());
            if (!(v >= 0.f && v <= 200.f))
                throw std::invalid_argument("--camera-delay-ms must be within [0, 200]");
            a.cameraDelayMs = v;
        }
        else if (key == "--obstacle-every") { a.enableObstacle = true; a.obstacleEvery = integer(value(), "--obstacle-every", 1); }
        else if (key == "--obstacle") a.enableObstacle = true;
        else if (key == "--no-obstacle") a.enableObstacle = false;
        else if (key == "--yellow-bezier-steer") { a.enableObstacle = true; a.yellowBezierSteer = true; }
        else if (key == "--force-yellow-bezier-steer") { a.enableObstacle = true; a.yellowBezierSteer = true; a.forceYellowBezierSteer = true; }
        else if (key == "--output") a.output = value();
        else if (key == "--max-frames") a.maxFrames = integer(value(), "--max-frames", 0);
        else if (key == "--save-every") a.saveEvery = integer(value(), "--save-every", 1);
        else if (key == "--tcp") a.tcp = true;
        else if (key == "--status") a.status = true;
        else if (key == "--sudoku") a.sudoku = true;
        else if (key == "--sudoku-dump") { a.sudoku = true; a.sudokuDump = value(); }
        else if (key == "--sudoku-every") { a.sudoku = true; a.sudokuEvery = integer(value(), "--sudoku-every", 1); }
        else if (key == "--single-edge-preview") a.singleEdgePreview = true;
        else if (key == "--no-cross-fill") a.crossFill = false;
        else if (key == "--single-edge-send") { a.singleEdgeSend = true; a.singleEdgePreview = true; a.publishCurvature = true; }
        else if (key == "--single-edge-arc-extend") { a.singleEdgeArcExtend = true; a.singleEdgePreview = true; }
        // 可信单边隐含“允许发送单边估计”和“开启曲率”，否则开关不会产生任何效果。
        else if (key == "--single-edge-trusted") {
            a.singleEdgeTrusted = true;
            a.singleEdgeSend = true;
            a.singleEdgePreview = true;
            a.publishCurvature = true;
        }
        else if (key == "--show") a.show = true;
        else if (key == "--vision-uart") a.visionUart = value();
        else if (key == "--hello") a.sendHello = true;
        else if (key == "--legacy-hello") a.sendHello = true;
        // 比赛预设：曲率必须开启才能让 F407 进入 READY；数独与路障距离检测一并打开。
        else if (key == "--race") { a.racePreset = true; a.publishCurvature = true; a.sudoku = true; a.enableObstacle = true; }
        else if (key == "--publish-curvature") a.publishCurvature = true;
        else if (key == "--publish-elements") { a.publishElements = true; a.publishCurvature = true; }
        else if (key == "--no-publish-elements") a.publishElements = false;
        else if (key == "--no-pose") a.publishPose = false;
        else if (key == "--mpc") a.enableMpc = true;
        else if (key == "--no-mpc") a.enableMpc = false;
        else if (key == "--mpc-inner-corridor") {
            const float m = vehicleCoordinate(value());
            if (!(m >= 0.02f && m <= 0.20f))
                throw std::invalid_argument("--mpc-inner-corridor must be within [0.02, 0.20] meters");
            a.mpcInnerCorridorM = m;
        }
        else throw std::invalid_argument("Unknown argument: " + key);
    }
    if (a.source.empty()) throw std::invalid_argument("An input source is required; use --help");
    if (a.cameraMjpg && a.source != "--camera")
        throw std::invalid_argument("--camera-mjpg requires --camera INDEX");
    const bool raceCamera = a.racePreset && a.source == "--camera";
    if (raceCamera) a.cameraMjpg = true;
    a.cameraFps = requestedFps.value_or(raceCamera ? 60 : 0);
    if (!a.visionUart.empty() && a.source != "--camera")
        throw std::invalid_argument("Vision UART output is allowed only with live --camera input, never image/video replay");
    // 自动握手是默认路径：允许只给 --vision-uart，由 STATUS 驱动 HELLO。
    // --hello 保留为旧部署的显式兜底：没有 STATUS 反向线时人工确认 STOP 后发一次。
    if (a.sendHello && a.visionUart.empty())
        throw std::invalid_argument("--hello requires --vision-uart DEV");
    a.legacyHello = a.sendHello;
    if (a.show && !std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY"))
        throw std::invalid_argument("--show needs a graphical display; on serial/SSH use --tcp instead");
    return a;
}

// 输出当前帧的视觉状态；不代表 STM32 的实际比赛状态或收包结果。
void printVisionStatus(int frame, const FrameResult& result, const ProcessOptions& options) {
    const char* cross = "NONE";
    if (result.cross == bird::CrossState::Begin) cross = "BEGIN";
    else if (result.cross == bird::CrossState::In) cross = "IN";
    const auto& obstacles = result.obstacles;
    const auto& wire = result.wireObservation;
    std::cout << "[vision] frame=" << frame
              << " seed=" << result.seedFound
              << " single_edge=" << result.singleEdge
              << " cross_filled=" << result.crossFilled
              << " edges=" << result.leftPoints << '/' << result.rightPoints
              << " cross=" << cross
              << " ring=" << bird::ringStateName(result.ring)
              << " path=" << result.selectedSide
              << " gap=" << (options.gapInputProvided ? task::gapPhaseName(result.gap.phase) : "NOT_CONNECTED")
              << " obstacle=" << (obstacles.hasPrimary ? obstacle::colorName(obstacles.primary.color) : "NONE")
              << " stable=" << (obstacles.hasPrimary && obstacles.primary.stable)
              << " task=" << (options.obstacleTaskInputProvided ? obstacle_task::phaseName(result.obstacleEvent.phase) : "NOT_CONNECTED")
              << " pp_valid=" << result.pursuit.valid
              << " mpc=" << result.mpcActive
              << (result.mpcCorridorClamped ? "(CLAMP)" : "")
              << " zebra=" << result.zebra.lapCount << (result.zebra.earlyDecel ? "(DECEL)" : "")
              << " rec_v=" << result.recommendedSpeedMps
              << " wire_mask=" << wire.validMask;
    if (result.ring != bird::RingState::None || result.ringBefore != bird::RingState::None ||
        !result.ringRejectReason.empty()) {
        std::cout << " ring_prev=" << bird::ringStateName(result.ringBefore)
                  << " ring_yaw_deg=" << result.ringAccumYawDeg
                  << " ring_yaw_src=" << result.ringYawSource
                  << " ring_memory_ms=" << result.memoryAgeMs
                  << " ring_memory_m=" << result.memoryTravelM
                  << " ring_reject=" << (result.ringRejectReason.empty() ? "-" : result.ringRejectReason);
    }
    if (result.rememberedEntrySide)
        std::cout << " entry_side=" << (result.rememberedEntrySide < 0 ? "L" : "R")
                  << " entry_remaining_m=" << result.rememberedEntryM;
    if (wire.validMask & vision_link::CurvatureValid)
        std::cout << " wire_curvature_milli=" << wire.curvatureMilli;
    if (wire.validMask & vision_link::LateralValid)
        std::cout << " wire_lat_mm=" << wire.lateralMm;
    if (wire.validMask & vision_link::HeadingValid)
        std::cout << " wire_hdg_mrad=" << wire.headingMrad;
    if (wire.validMask & vision_link::TrackCurvatureValid)
        std::cout << " wire_track_k_milli=" << wire.trackCurvatureMilli;
    if (wire.validMask & vision_link::DistanceValid)
        std::cout << " wire_dist_mm=" << wire.distanceMm;
    if (result.selectedSide == "POST_DEBUG" && wire.tagId == 7)
        std::cout << " post_left_mm=" << wire.lateralMm;
    std::cout << std::endl;
}

// 运行总流程：准备输入与配置 -> 逐帧调用视觉处理 -> 输出统计/CSV/调试图。
// 本程序只分析图像，不向电机或底盘发送控制命令。
int main(int argc, char** argv) {
    try {
#ifdef __linux__
        // 关键防断联保护：
        //   1) 忽略 SIGHUP：电脑休眠、合盖、WiFi 抖动导致 SSH 断开时，绝不杀掉车上运行的 ./vision；
        //   2) 忽略 SIGPIPE：TCP 图传断连或 SSH 终端管道关闭后，写 stdout/socket 绝不终止进程；
        //   3) SIGINT / SIGTERM 置位优雅退出标志，确保相机与日志正常收尾。
        std::signal(SIGHUP, SIG_IGN);
        std::signal(SIGPIPE, SIG_IGN);
        std::signal(SIGINT, onTerminateSignal);
        std::signal(SIGTERM, onTerminateSignal);
#endif
        if (argc == 2 && std::string(argv[1]) == "--help") { usage(); return 0; }
        const auto args = parse(argc, argv);
        // Orange Pi Zero 3 是 4 核 A53：主循迹 + 相机 + 数独 worker 已经占 3 个核，
        // OpenCV 再开 4 线程会互相抢核。--opencv-threads 1 常能收紧主循环抖动。
        if (args.opencvThreads > 0) cv::setNumThreads(args.opencvThreads);
        ProcessOptions options;
        options.mode = args.mode;
        options.vehiclePoint = args.vehiclePoint;
        options.lookaheadPx = args.lookaheadPx;
        options.ringLookaheadPx = args.ringLookaheadPx;
        options.ringEntryLeadMs = args.ringEntryLeadMs;
        options.ringBezierHandleRatio = args.ringBezierHandleRatio;
        options.ringExitHandoffM = args.ringExitHandoffM;
        options.obstacleEvery = args.obstacleEvery;
        options.enableObstacle = args.enableObstacle;
        const bool liveUartBypassOwnedByF407 = !args.visionUart.empty() && !args.forceYellowBezierSteer;
        options.yellowBezierSteer = args.yellowBezierSteer && !liveUartBypassOwnedByF407;
        if (args.yellowBezierSteer && liveUartBypassOwnedByF407) {
            std::cerr << "[yellow] Live --vision-uart mode uses F407 200Hz IMU+encoder fixed-angle RIGHT bypass; "
                         "ignoring --yellow-bezier-steer to keep clean entry_yaw "
                         "(pass --force-yellow-bezier-steer only if F407 bypass is disabled).\n";
        }
        if (args.status)
            std::cerr << "[vision] obstacle_detection=" << (args.enableObstacle ? "on" : "off")
                      << " every=" << args.obstacleEvery
                      << " yellow_bezier_steer=" << (options.yellowBezierSteer ? "on" : "off") << '\n';
        if (args.status)
            std::cout << "[vision] vehicle_point_px=" << args.vehiclePoint.x << ',' << args.vehiclePoint.y
                      << " lookahead_px=" << args.lookaheadPx
                      << " ring_lookahead_px=" << args.ringLookaheadPx << '\n';
        // 没有窗口订阅、--show 或输出图目录时跳过诊断绘图，保留数值处理结果。
        options.renderDiagnostics = args.show || !args.output.empty();
        options.curvature.enabled = args.publishCurvature;
        options.singleEdgePreview = args.singleEdgePreview;
        options.singleEdgeTrusted = args.singleEdgeTrusted;
        options.singleEdgeArcExtend = args.singleEdgeArcExtend;
        options.crossFill = args.crossFill;
        options.curvature.publishSingleEdge = args.singleEdgeSend;
        options.curvature.publishElements = args.publishElements;
        options.curvature.publishPose = args.publishPose;
        // --no-pose 同时关闭 bit0/bit1/bit5；正常模式下即使 MPC 抑制 bit0/bit1，
        // bit5 仍单独发送给 F407 做速度规划（真实道路曲率）。
        options.curvature.publishTrackCurvature = args.publishPose;
        options.enableMpc = args.enableMpc;
        options.mpcConfig.ringInnerCorridorM = args.mpcInnerCorridorM;
        if (args.status)
            std::cout << "[vision] mpc=" << (options.enableMpc ? "on" : "off")
                      << " inner_corridor_m=" << options.mpcConfig.ringInnerCorridorM << '\n';
        if (args.singleEdgeTrusted)
            std::cerr << "Single-edge estimates are published as MEASURED (no bit4, confidence 1000); "
                         "F407 will NOT degrade them. Use --single-edge-send instead when a dropped edge "
                         "must stay degraded.\n";
        else if (args.singleEdgeSend)
            std::cerr << "Single-edge estimates will be published as TYPE=1 bit4 with confidence 450; "
                         "F407 treats them as degraded (0.18 m/s, no restart, no gap recovery).\n";
        if (args.publishCurvature && args.singleEdgePreview && !args.singleEdgeSend)
            std::cerr << "Single-edge estimates generate a local preview only; add --single-edge-send to publish bit4.\n";
        if (args.publishCurvature)
            std::cerr << "Curvature publishing enabled: TYPE=1 LEFT-positive; verify calibration and controller sign.\n";
        if (!args.configPath.empty()) options.frontend = track::loadConfig(args.configPath);
        if (args.mode == TrackMode::Hsv) {
            std::cerr << "HSV thresholds are provisional; validate them on venue recordings.\n";
        }
        // 阶段 1：打开唯一的数据源。图片用于单帧检查，视频用于可重复回放，
        // 摄像头用于实时观察；三种入口共用后面的同一处理链路。
        cv::VideoCapture capture;
        cv::Mat image;
        // 相机打开/配置抽成可重复调用的函数：启动失败也要保活并退避重试，
        // 否则拔了相机的车会表现为"香橙派不在线"而不是"相机无法确认"。
        int cameraIndex = args.source == "--camera" ? integer(args.path, "--camera", 0) : -1;
#ifdef __linux__
        // 首次成功打开相机时自动快照当前 V4L2 曝光/增益/动态降帧参数；
        // 若运行中发生 USB 瞬断（errno=19 No such device）重连，即使外部通过 v4l2-ctl 配置
        // 且未传 --camera-exposure，也会在重开时自动恢复手动曝光与 dynamic_framerate=0，
        // 彻底避免重枚举复位成 auto_exp=3 + 动态降帧后帧率永久锁死在 8 fps。
        V4l2ControlSnapshot savedV4l2;
#endif
        const auto openCamera = [&](bool isReopen) -> bool {
            capture.release();
            if (!capture.open(cameraIndex, cv::CAP_V4L2)) {
                /* 摄像头重新枚举后 /dev/videoN 可能变化：按索引 0..7 自动扫描一次。
                 * v4l2-ctl 的曝光设置仍以实际打开的节点为准，失败时仅退回默认曝光。 */
                const int requested = cameraIndex;
                bool found = false;
                if (cameraIndex >= 0) {
                    for (int idx = 0; idx < 8; ++idx) {
                        if (idx == requested) continue;
                        if (capture.open(idx, cv::CAP_V4L2)) {
                            cameraIndex = idx;
                            found = true;
                            break;
                        }
                        capture.release();
                    }
                }
                if (!found) return false;
                std::cerr << "[camera] index " << requested << " failed; using /dev/video"
                          << cameraIndex << "\n";
            }
            // 仅按需请求 MJPG；它不能修复 USB 降速或驱动本身不出帧的问题。
            if (args.cameraMjpg && !capture.set(cv::CAP_PROP_FOURCC,
                cv::VideoWriter::fourcc('M', 'J', 'P', 'G'))) {
                std::cerr << "[camera] device rejected MJPG; check v4l2-ctl --list-formats-ext\n";
            }
            capture.set(cv::CAP_PROP_FRAME_WIDTH, config::kInputWidth);
            capture.set(cv::CAP_PROP_FRAME_HEIGHT, config::kInputHeight);
            // 帧率与曝光控制：
            // 未传 --camera-exposure 时保留首次打开前的 v4l2-ctl 设置，并在热重连时自动恢复快照；
            // 显式传 --camera-exposure 0 恢复自动曝光，>0 锁定手动快门（单位 0.1ms）。
            if (args.cameraFps > 0) capture.set(cv::CAP_PROP_FPS, args.cameraFps);
            if (args.cameraExposureSpecified) {
                if (args.cameraExposure > 0) {
                    // OpenCV 4.6 的 V4L2 后端默认 normalizePropRange=false，
                    // CAP_PROP_AUTO_EXPOSURE 直接取 V4L2 menu 原值：1=Manual、3=Aperture Priority。
                    // 只有设置 OPENCV_VIDEOIO_V4L_RANGE_NORMALIZED=1 时才是 0.25/0.75 的归一化约定。
                    // 下面还会用 VIDIOC_S_CTRL 按 control ID 再写一次并回读，OpenCV 这里只是兜底。
                    capture.set(cv::CAP_PROP_AUTO_EXPOSURE, 1.0);
                    capture.set(cv::CAP_PROP_EXPOSURE, static_cast<double>(args.cameraExposure));
                } else {
                    capture.set(cv::CAP_PROP_AUTO_EXPOSURE, 3.0);
                }
            }
            if (args.cameraGain >= 0) {
                capture.set(cv::CAP_PROP_GAIN, static_cast<double>(args.cameraGain));
            }
            // V4L2 双缓冲（ping-pong）：BUFFERSIZE=1 时 OpenCV 解码+处理期间内核队列为 0，
            // uvcvideo 必定丢弃下一帧导致 60fps 被硬砍半成 30fps；双缓冲配合独立采集线程
            // 既让驱动永不断流（真 60fps），又通过覆盖最新帧槽把排队延迟压在 1 帧以内。
            const bool bufferAccepted = capture.set(cv::CAP_PROP_BUFFERSIZE, 2);
            int dynFpsReported = -1;
            int v4l2AutoExposure = -1;
            int v4l2Exposure = -1;
            int v4l2Gain = -1;
            bool restoredAfterReopen = false;
#ifdef __linux__
            {
                V4l2ControlSnapshot requested;
                if (isReopen && savedV4l2.captured) {
                    requested = savedV4l2;
                    restoredAfterReopen = true;
                }
                if (args.cameraExposureSpecified) {
                    const bool manual = args.cameraExposure > 0;
                    requested.hasAutoExposure = true;
                    requested.autoExposure = manual
                        ? static_cast<int>(V4L2_EXPOSURE_MANUAL)
                        : static_cast<int>(V4L2_EXPOSURE_APERTURE_PRIORITY);
                    if (manual) {
                        requested.hasExposureAbs = true;
                        requested.exposureAbs = args.cameraExposure;
                        requested.hasDynamicFramerate = true;
                        requested.dynamicFramerate = 0;
                    }
                    requested.captured = true;
                }
                if (args.cameraGain >= 0) {
                    requested.hasGain = true;
                    requested.gain = args.cameraGain;
                    requested.captured = true;
                }
                if (args.cameraFps >= 30) {
                    requested.hasDynamicFramerate = true;
                    requested.dynamicFramerate = 0;
                    requested.captured = true;
                }
                if (requested.captured) {
                    const V4l2ApplyResult applied =
                        applyV4l2Controls(cameraIndex, requested);
                    if (args.cameraExposureSpecified && !applied.ok) {
                        std::cerr << "[camera] ERROR: --camera-exposure "
                                  << args.cameraExposure
                                  << " was not fully applied; see the FAILED lines above. "
                                     "The image may still use the previous exposure.\n";
                    }
                }
                const auto currentV4l2 = readV4l2Controls(cameraIndex);
                if (currentV4l2.hasAutoExposure) v4l2AutoExposure = currentV4l2.autoExposure;
                if (currentV4l2.hasExposureAbs) v4l2Exposure = currentV4l2.exposureAbs;
                else if (currentV4l2.hasExposure) v4l2Exposure = currentV4l2.exposure;
                if (currentV4l2.hasGain) v4l2Gain = currentV4l2.gain;
                if (currentV4l2.hasDynamicFramerate) dynFpsReported = currentV4l2.dynamicFramerate;
                if (!savedV4l2.captured && currentV4l2.captured) {
                    savedV4l2 = currentV4l2;
                    if (args.cameraFps >= 30) {
                        savedV4l2.hasDynamicFramerate = true;
                        savedV4l2.dynamicFramerate = 0;
                    }
                }
            }
#else
            (void)isReopen;
#endif
            const auto format = static_cast<unsigned>(capture.get(cv::CAP_PROP_FOURCC));
            const char fourcc[] = {static_cast<char>(format & 0xff),
                static_cast<char>((format >> 8) & 0xff), static_cast<char>((format >> 16) & 0xff),
                static_cast<char>((format >> 24) & 0xff), 0};
            std::cerr << "Camera requested " << (args.cameraMjpg ? "MJPG " : "") << "640x480, reported "
                      << capture.get(cv::CAP_PROP_FRAME_WIDTH) << 'x'
                      << capture.get(cv::CAP_PROP_FRAME_HEIGHT) << " fourcc=" << fourcc
                      << ", fps=" << capture.get(cv::CAP_PROP_FPS)
                      << ", auto_exp=" << v4l2AutoExposure
                      << ", exp=" << v4l2Exposure
                      << ", gain=" << v4l2Gain
                      << ", cv_auto_exp=" << capture.get(cv::CAP_PROP_AUTO_EXPOSURE)
                      << ", cv_exp=" << capture.get(cv::CAP_PROP_EXPOSURE)
                      << ", cv_gain=" << capture.get(cv::CAP_PROP_GAIN)
                      << ", dyn_fps=" << dynFpsReported
                      << ", buffer_size_2_accepted=" << bufferAccepted
                      << (restoredAfterReopen ? ", v4l2_restored=1" : "") << '\n';
            return true;
        };
        const bool liveStatusGate = (args.source == "--camera" &&
                                     !args.visionUart.empty() && !args.cameraProbe);
        if (args.source == "--image") {
            image = cv::imread(args.path, cv::IMREAD_COLOR);
            if (image.empty()) throw std::runtime_error("Cannot read image: " + args.path);
        } else if (args.source == "--video") {
            if (!capture.open(args.path)) throw std::runtime_error("Cannot open video: " + args.path);
        } else if (!liveStatusGate && !openCamera(false)) {
            if (args.cameraProbe) {
                std::cerr << "[camera] probe: cannot open camera " << cameraIndex << '\n';
                return 1;
            }
            // 相机暂时不可用不退进程：主循环会继续发 CAMERA_STATUS=0 并周期重试。
            std::cerr << "[camera] cannot open camera " << cameraIndex
                      << " at startup; staying alive and retrying. Check v4l2-ctl --list-devices.\n";
        }
        if (args.cameraProbe) {
            if (args.source != "--camera")
                throw std::invalid_argument("--camera-probe requires --camera");
            if (!capture.isOpened()) return 1;
            cv::Mat probe;
            double lumaSum = 0.0;
            int frames = 0;
            for (int i = 0; i < 10; ++i) {
                if (!capture.read(probe) || probe.empty()) break;
                if (i < 2) continue; // 丢掉切换曝光后的旧帧
                const cv::Scalar mean = cv::mean(probe);
                lumaSum += 0.114 * mean[0] + 0.587 * mean[1] + 0.299 * mean[2];
                ++frames;
            }
            const double luma = frames > 0 ? lumaSum / frames : -1.0;
            std::cerr << "[camera] probe: frames=" << frames;
            if (luma >= 0.0) std::cerr << " mean_luma=" << static_cast<int>(luma + 0.5);
            std::cerr << " (0..255)\n";
#ifdef __linux__
            const auto after = readV4l2Controls(cameraIndex);
            std::cerr << "[camera] probe readback after stream: auto_exp="
                      << (after.hasAutoExposure ? after.autoExposure : -1)
                      << ", exp=" << (after.hasExposureAbs ? after.exposureAbs
                                        : (after.hasExposure ? after.exposure : -1))
                      << ", gain=" << (after.hasGain ? after.gain : -1)
                      << ", dyn_fps=" << (after.hasDynamicFramerate ? after.dynamicFramerate : -1)
                      << '\n';
#endif
            capture.release();
            return luma >= 0.0 ? 0 : 1;
        }
        // 阶段 2：按需启用远程看图，并准备本次运行的输出目录和逐帧 CSV。
        // 输出目录必须是新目录，避免误覆盖已有测试结果。
        std::unique_ptr<vision_link::SerialSender> visionSender;
        std::optional<vision_link::Handshake> handshake;
        std::uint32_t visionSession = 0;
        if (!args.visionUart.empty()) {
            std::random_device random;
            visionSession = (static_cast<std::uint32_t>(random()) << 1) ^ static_cast<std::uint32_t>(random());
            if (visionSession == 0) visionSession = 1;
            visionSender = std::make_unique<vision_link::SerialSender>(args.visionUart, visionSession);
            handshake.emplace(visionSession);
            std::cerr << "Vision UART enabled at 115200 8N1. Automatic HELLO waits for a F407 STATUS frame "
                         "with allow_hello=1; nothing is sent while the car is RUN.\n";
            // 仅在显式要求、且尚未收到 STATUS 时，才允许旧部署的单次 HELLO 兜底。
            if (args.legacyHello && handshake->enableLegacy(0)) {
                visionSender->sendHello();
                std::cerr << "Legacy one-shot HELLO sent because --legacy-hello was given and no STATUS was seen. "
                             "Remove this flag once the F407 TX wire exists.\n";
            }
        }
        const bool visionGateActive = liveStatusGate && visionSender && handshake;
        if (visionGateActive)
            std::cerr << "[camera] vision gate enabled: camera opens only while F407 STATUS requests it\n";
        if (args.racePreset)
            std::cerr << "race preset: publish_curvature=1 sudoku=1 (handshake unchanged)\n";
        if (args.singleEdgeSend)
            std::cerr << "[link] bit4 estimated curvature is NOT launchable; only valid for degraded driving.\n";
        // 控制端 Menu_StartCondition 要求 valid_mask 含曲率有效位且不含 bit4，
        // 所以没开曲率时车永远到不了 READY，必须醒目告警而不是静默通过。
        if (visionSender && !args.publishCurvature)
            std::cerr << "[link] WARNING: --publish-curvature is OFF. F407 launch requires "
                         "VISION_CURVATURE_VALID; the car will never reach READY "
                         "(it will show 'no valid curvature').\n";
        if (visionSender && !args.sudoku)
            std::cerr << "[link] NOTE: --sudoku is OFF; the end-of-race board will be missing tiles.\n";
        if (args.tcp) remote.enable();
        // 数独识别器：只有显式 --sudoku 才启用，避免每帧额外做 ArUco 与模板匹配。
        std::optional<sudoku::TileReader> tileReader;
        if (args.sudoku) tileReader.emplace(2);
        if (args.sudoku && !args.sudokuDump.empty()) {
            if (fs::create_directory(args.sudokuDump)) tileReader->setDumpDir(args.sudokuDump);
            else std::cerr << "Sudoku dump directory already exists; dump disabled: " << args.sudokuDump << '\n';
        }
        std::array<std::string, 4> lastSudokuSignature; // 终端只在状态变化时打印
        std::string lastTagText;                         // 上次打印的 Tag 编号集合
        bool sudokuPrinted = false;                      // 完整题面与答案（含近距升级变更）打印标记
        sudoku::Grid6 lastPrintedBoard{};                // 最近一次打印的 6×6 题面，升级覆盖时重新打印
        // TYPE=2 重发、第二圈数独区与异步数独线程安全状态。
        std::array<std::uint32_t, 4> tileNextResendMs{};
        std::array<std::uint8_t, 4> tileResendCount{};
        std::array<std::uint8_t, 4> tileUpgradeResends{}; // 近距升级覆写后额外补发 2 次，防单帧串口丢包
        std::array<bool, 4> tileLatchedFlag{};
        std::array<bool, 4> tileLocalizedFlag{};
        std::array<sudoku::Grid3, 4> tileLatchedCopy{};
        sudoku::Grid6 dashPuzzle{}, dashPreview{}, dashSolution{}, dashSolvedBoard{};
        bool dashHasSolution = false;
        bool dashHasUniqueSolution = false;
        std::uint8_t dashAckedMask = 0U;
        std::vector<int> dashTagIds;
        std::vector<std::vector<cv::Point2f>> dashTagCorners;
        std::vector<float> dashTagSizes;
        std::uint64_t dashTagsAtMs = 0;
        double dashFps = 0.0;
        double dashSudokuMs = 0.0;
        std::uint32_t lastLinkSession = 0;
        std::uint32_t sudokuSession = visionSession;
        bool lastAutonomous = false;
        std::uint8_t lastSudokuEpoch = 0U;
        bool lastSudokuPause = false;
        sudoku::TagZone lastTagZone{};
        std::uint64_t lastTagZoneMs = 0;
        double sudokuMsLast = 0.0;
        std::atomic<std::uint32_t> sudokuGeneration{0};
        std::ofstream csv;
        std::ofstream sudokuCsv;
        std::ofstream statusCsv;
        const bool liveCamera = args.source == "--camera";
        bool imageSaveDisabled = false;
        bool csvWriteDisabled = false;
        auto checkCsv = [&](std::ofstream& stream) {
            if (csvWriteDisabled || stream) return;
            if (!liveCamera) throw std::runtime_error("CSV write failed");
            csvWriteDisabled = true;
            std::cerr << "[warn] CSV write failed (disk full?): disabling further CSV writes; vision continues running\n";
        };
        if (!args.output.empty()) {
            std::error_code ec;
            if (!fs::create_directory(args.output, ec)) {
                if (!liveCamera) throw std::runtime_error(ec ? ec.message() : "Output directory already exists");
                imageSaveDisabled = csvWriteDisabled = true;
                std::cerr << "[warn] Cannot create new output directory; continuing without PNG or CSV saves\n";
            }
        }
        if (!args.output.empty() && !csvWriteDisabled) {

            csv.open(fs::path(args.output) / "frames.csv");
            checkCsv(csv);
            csv << "frame,source_ms,arrival_us,exposure_us,processing_ms,mode,seed_found,seed_y,blue_support,left_points,right_points,cross,ring,side,preview_found,pp_valid,lateral_m,curvature,steering_deg,gap_phase,gap_fault,gap_distance_m,gap_heading_hold,gap_hold_last_steering,gap_speed_mps,obstacle_count,obstacle_color,obstacle_x,obstacle_y,obstacle_area_px,obstacle_confidence,obstacle_stable,obstacle_event_id,obstacle_phase,obstacle_action,obstacle_event_color,obstacle_event_x,obstacle_event_y,obstacle_event_confidence,obstacle_command_valid,obstacle_fault,wire_valid_mask,wire_curvature_milli,wire_confidence,wire_element,wire_distance_mm,zebra_near_mm,zebra_far_mm,zebra_confirmed,sudoku_ms,tile_mask,yaw_source,accum_yaw_deg\n";
            statusCsv.open(fs::path(args.output) / "status.csv");
            checkCsv(statusCsv);
            statusCsv << "rx_us,seq,has_v5,uptime_ms,yaw_mrad,gyro_mrad_s,motion_flags,motion_epoch,omega_ref_mrad_s,speed_cmd_mmps,odom_mm,speed_mmps\n";
            if (tileReader) {
                sudokuCsv.open(fs::path(args.output) / "sudoku.csv");
                checkCsv(sudokuCsv);
                sudokuCsv << "frame,tile,c0,c1,c2,c3,c4,c5,c6,c7,c8,age_ms,sent\n";
            }
        }
        resetVisionState();
        ring_motion::RingMotionBuffer ringMotionBuffer;
        bool hasPrevExposureUs = false;
        std::int64_t prevExposureUs = 0;
        auto previousRing = bird::RingState::None;
        int frames = 0, valid = 0;
        using Clock = std::chrono::steady_clock;
        const auto start = Clock::now();
        // 串口握手与相机状态节拍；所有串口读写都留在主线程，避免与采集线程交错。
        using LinkClock = std::chrono::steady_clock;
        const auto linkStart = LinkClock::now();
        const auto linkMs = [&] {
            return static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(LinkClock::now() - linkStart).count());
        };
        std::uint64_t lastCameraStatusMs = 0;
        std::uint64_t lastSpeedAtMs = 0;
        final_task::DebugPostDetector debugPost;
        bool debugPostMode = false;
        std::atomic<bool> cameraStreaming{false};
        std::atomic<std::uint64_t> lastDecodedMs{0};
        std::atomic<bool> cameraEnabled{!visionGateActive};
        // 异步相机采集线程（仅 --camera 启用）：在独立核心上并行完成 V4L2 grab + MJPG 解码，
        // 始终保留最新一帧供主线程消费，彻底避免 MJPG 解码与算法串行叠加掉帧。
        struct AsyncCameraGrabber {
            std::mutex mutex;
            std::condition_variable cv;
            cv::Mat latestFrame;
            Clock::time_point latestTimestamp{};
            std::uint64_t latestSeq = 0;
            double maxGrabGapMs = 0, maxDecodeMs = 0;
            std::atomic<bool> stop{false};
            std::thread worker;
            ~AsyncCameraGrabber() {
                stop.store(true, std::memory_order_relaxed);
                cv.notify_all();
                if (worker.joinable()) worker.join();
            }
        } grabber;
        std::uint64_t consumedCameraSeq = 0;
        if (args.source == "--camera") {
            grabber.worker = std::thread([&] {
                std::uint64_t nextRetryMs = 0;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5
                std::vector<cv::VideoCapture> streams;
                std::vector<int> ready;
                bool useWaitAny = true;
#endif
                while (!grabber.stop.load(std::memory_order_relaxed)) {
                    if (!cameraEnabled.load(std::memory_order_relaxed)) {
                        cameraStreaming.store(false, std::memory_order_relaxed);
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5
                        streams.clear();
#endif
                        if (capture.isOpened()) capture.release();
                        {
                            std::lock_guard<std::mutex> lock(grabber.mutex);
                            if (!grabber.latestFrame.empty()) grabber.latestFrame.release();
                            grabber.latestTimestamp = {};
                        }
                        nextRetryMs = 0;
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        continue;
                    }
                    cv::Mat decoded;
                    Clock::time_point grabbedAt{};
                    bool ok = false;
                    try {
                        bool grabbed = false;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5
                        // V4L2 首帧启动后使用限时等待。waitAny 已 grab，不能再 grab 丢掉一帧。
                        if (useWaitAny && !streams.empty()) {
                            try {
                                grabbed = cv::VideoCapture::waitAny(streams, ready, 250000000) && !ready.empty();
                            } catch (const cv::Exception& ex) {
                                if (ex.code != cv::Error::StsNotImplemented) throw;
                                useWaitAny = false;
                                streams.clear();
                                grabbed = capture.grab();
                            }
                        } else
#endif
                        {
                            grabbed = capture.isOpened() && capture.grab();
                        }
                        grabbedAt = Clock::now();
                        ok = grabbed && capture.retrieve(decoded) && !decoded.empty();
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5
                        if (ok && useWaitAny && streams.empty()) streams.push_back(capture);
#endif
                    } catch (const cv::Exception& ex) {
                        std::cerr << "[camera] capture failed: " << ex.what() << '\n';
                    }
                    if (!ok) {
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5
                        streams.clear();
#endif
                        // 超时后先关闭故障流，重试间隔内不能退回无超时的首帧 grab。
                        if (capture.isOpened()) capture.release();
                        cameraStreaming.store(false, std::memory_order_relaxed);
                        const auto nowMs = linkMs();
                        if (nowMs >= nextRetryMs) {
                            nextRetryMs = nowMs + 500;
                            bool reopened = false;
                            try { reopened = openCamera(true); }
                            catch (const cv::Exception& ex) {
                                std::cerr << "[camera] reopen error: " << ex.what() << '\n';
                            }
                            std::cerr << "[camera] frame read failed; reopen "
                                      << (reopened ? "succeeded" : "failed") << '\n';
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        continue;
                    }
                    const auto decodedAt = Clock::now();
                    lastDecodedMs.store(linkMs(), std::memory_order_relaxed);
                    cameraStreaming.store(true, std::memory_order_relaxed);
                    {
                        std::lock_guard<std::mutex> lock(grabber.mutex);
                        if (grabber.latestTimestamp != Clock::time_point{})
                            grabber.maxGrabGapMs = std::max(grabber.maxGrabGapMs,
                                std::chrono::duration<double, std::milli>(grabbedAt - grabber.latestTimestamp).count());
                        grabber.maxDecodeMs = std::max(grabber.maxDecodeMs,
                            std::chrono::duration<double, std::milli>(decodedAt - grabbedAt).count());
                        grabber.latestFrame = std::move(decoded);
                        grabber.latestTimestamp = grabbedAt;
                        ++grabber.latestSeq;
                    }
                    grabber.cv.notify_one();
                }
            });
        }
        // 相机模式下数独识别由后台线程执行，主循环只提交图像和接收结果。
        struct AsyncSudokuBatch {
            std::vector<sudoku::ConfirmedTile> confirmed;
            Clock::time_point capturedAt{};
            int frameIndex = 0;
            double elapsedMs = 0.0;
            std::vector<int> ids;
            std::vector<std::vector<cv::Point2f>> corners;
            std::vector<float> sizes;
            std::array<sudoku::TileReader::State, 4> states{};
            std::array<std::string, 4> signatures{};
            bool hasConfirmedBoard = false;
            sudoku::Grid6 confirmedBoard{};
            std::array<bool, 4> latched{};
            std::array<sudoku::Grid3, 4> latchedCells{};
            sudoku::TagZone zone{};
            std::uint32_t generation = 0;
        };
        struct AsyncSudokuWorker {
            std::mutex mutex;
            std::condition_variable cv;
            cv::Mat pendingFrame;
            Clock::time_point pendingStamp{};
            int pendingFrameIndex = 0;
            bool pendingHotZone = false;
            int pendingExpectedTile = -1;
            bool pendingDigits = false;
            bool hasPending = false;
            bool busy = false;
            bool resetPending = false;
            std::deque<AsyncSudokuBatch> results;
            std::atomic<bool> stop{false};
            std::thread worker;
            ~AsyncSudokuWorker() {
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    stop.store(true, std::memory_order_relaxed);
                }
                cv.notify_all();
                if (worker.joinable()) worker.join();
            }
        } sudokuWorker;
        const bool asyncSudokuEnabled = (args.source == "--camera" && tileReader.has_value());
        if (asyncSudokuEnabled) {
            sudokuWorker.worker = std::thread([&] {
                while (true) {
                    cv::Mat jobFrame;
                    Clock::time_point jobStamp{};
                    int jobFrameIndex = 0;
                    bool jobHotZone = false;
                    bool resetReader = false;
                    int jobExpectedTile = -1;
                    bool jobDigits = false;
                    std::uint32_t gen = 0;
                    {
                        std::unique_lock<std::mutex> lock(sudokuWorker.mutex);
                        sudokuWorker.cv.wait(lock, [&] {
                            return sudokuWorker.hasPending || sudokuWorker.stop.load(std::memory_order_relaxed);
                        });
                        if (sudokuWorker.stop.load(std::memory_order_relaxed)) break;
                        jobFrame = std::move(sudokuWorker.pendingFrame);
                        jobStamp = sudokuWorker.pendingStamp;
                        jobFrameIndex = sudokuWorker.pendingFrameIndex;
                        jobHotZone = sudokuWorker.pendingHotZone;
                        jobExpectedTile = sudokuWorker.pendingExpectedTile;
                        jobDigits = sudokuWorker.pendingDigits;
                        sudokuWorker.hasPending = false;
                        sudokuWorker.busy = true;
                        resetReader = sudokuWorker.resetPending;
                        sudokuWorker.resetPending = false;
                        gen = sudokuGeneration.load(std::memory_order_relaxed);
                    }
                    const auto tS0 = Clock::now();
                    AsyncSudokuBatch batch;
                    batch.capturedAt = jobStamp;
                    batch.frameIndex = jobFrameIndex;
                    batch.generation = gen;
                    {
                        if (resetReader) tileReader->reset();
                        batch.confirmed = tileReader->readAll(jobFrame, sudoku::Config{}, jobHotZone,
                                                              -1, jobDigits, jobExpectedTile);
                        batch.elapsedMs = std::chrono::duration<double, std::milli>(Clock::now() - tS0).count();
                        batch.ids = tileReader->lastIds();
                        batch.corners = tileReader->lastCorners();
                        batch.sizes = tileReader->lastSizes();
                        for (int t = 0; t < 4; ++t) {
                            batch.states[static_cast<std::size_t>(t)] = tileReader->state(t);
                            batch.signatures[static_cast<std::size_t>(t)] = tileReader->signature(t);
                            batch.latched[static_cast<std::size_t>(t)] = tileReader->tileLatched(t);
                            batch.latchedCells[static_cast<std::size_t>(t)] = tileReader->latchedCells(t);
                        }
                        batch.hasConfirmedBoard = tileReader->confirmedBoard(batch.confirmedBoard);
                        batch.zone = tileReader->tagZone();
                    }
                    if (gen != sudokuGeneration.load(std::memory_order_relaxed)) {
                        /* 识别期间发生了新比赛/重绑 reset：丢弃这份旧结果，绝不把旧块带回来。 */
                        std::lock_guard<std::mutex> lock(sudokuWorker.mutex);
                        sudokuWorker.busy = false;
                        continue;
                    }
                    {
                        std::lock_guard<std::mutex> lock(sudokuWorker.mutex);
                        sudokuWorker.busy = false;
                        sudokuWorker.results.push_back(std::move(batch));
                        if (sudokuWorker.results.size() > 8) sudokuWorker.results.pop_front();
                    }
                }
            });
        }
        // 新会话或 F407 进入自主 RUN（新一轮发车）时清空数独锁存/重发状态。
        // 异步识别器只由 worker 重置，主循环无需等待在途识别。
        auto resetSudokuState = [&] {
            if (tileReader) {
                {
                    std::lock_guard<std::mutex> lock(sudokuWorker.mutex);
                    sudokuGeneration.fetch_add(1, std::memory_order_relaxed);
                    if (asyncSudokuEnabled) sudokuWorker.resetPending = true;
                    else tileReader->reset();
                    sudokuWorker.hasPending = false;
                    sudokuWorker.pendingFrame.release();
                    sudokuWorker.results.clear();
                }
            }
            lastSudokuSignature.fill(std::string{});
            lastTagText.clear();
            sudokuPrinted = false;
            lastPrintedBoard.fill(0);
            lastTagZone = {};
            lastTagZoneMs = 0;
            tileNextResendMs.fill(0U);
            tileResendCount.fill(0U);
            tileUpgradeResends.fill(0U);
            tileLatchedFlag.fill(false);
            tileLocalizedFlag.fill(false);
            for (auto& c : tileLatchedCopy) c.fill(0);
            dashPuzzle.fill(0);
            dashPreview.fill(0);
            dashSolution.fill(0);
            dashSolvedBoard.fill(0);
            dashHasSolution = false;
            dashHasUniqueSolution = false;
            dashAckedMask = 0U;
            dashTagIds.clear();
            dashTagCorners.clear();
            dashTagSizes.clear();
            dashTagsAtMs = 0;
        };
        // 完赛停车后后台自动重绑新会话时调用：保留已识别/已解出的数独展示结果，
        // 只作废在途异步任务并停掉旧会话的 TYPE=2 重发，避免把上一场的旧块发进新会话。
        auto stopSudokuResendAndWorkers = [&] {
            if (tileReader) {
                std::lock_guard<std::mutex> lock(sudokuWorker.mutex);
                sudokuGeneration.fetch_add(1, std::memory_order_relaxed);
                sudokuWorker.hasPending = false;
                sudokuWorker.pendingFrame.release();
                sudokuWorker.results.clear();
            }
            tileNextResendMs.fill(0U);
            tileResendCount.fill(0U);
            tileUpgradeResends.fill(0U);
        };
        std::string lastPhaseText;
        std::string lastUartError;
        int uartConsecutiveErrors = 0;
        auto safeUartCall = [&](auto&& fn) -> bool {
            try {
                fn();
                uartConsecutiveErrors = 0;
                return true;
            } catch (const std::exception& ex) {
                ++uartConsecutiveErrors;
                if (lastUartError != ex.what()) {
                    lastUartError = ex.what();
                    std::cerr << "[link] UART error (ignored, vision stays alive): " << ex.what() << '\n';
                }
                if (visionSender && uartConsecutiveErrors >= 5) {
                    uartConsecutiveErrors = 0;
                    try {
                        visionSender->reopen();
                        std::cerr << "[link] UART reopened automatically\n";
                    } catch (const std::exception&) {
                    }
                }
                return false;
            }
        };
        double processTotalMs = 0;
        auto reportStart = start;
        auto nextTcpPreview = start;
        std::optional<Clock::time_point> prevFrameStamp;
        auto previewResume = start;
        auto nextStallLog = start + std::chrono::milliseconds(200);
        std::optional<Clock::time_point> lastTrackSent;
        double maxSendGapMs = 0, maxDecodeMs = 0, maxCameraGapMs = 0;
        int sendErrors = 0;
        std::uint64_t overwritten = 0;
        double maxFrameGapMs = 0, maxProcessingMs = 0, maxReadyAgeMs = 0;
        int over20ms = 0;
        int reportFrames = 0, reportValid = 0, uartSent = 0, uartStale = 0, reportSudokuRuns = 0;
        double reportCaptureMs = 0, reportProcessingMs = 0, reportSudokuMs = 0;
        // 阶段 3：逐帧处理。记录来源时间和处理耗时；CSV 对每帧留档，
        // 图片按 saveEvery 抽样，减少长视频产生的磁盘占用。
        while (!g_stopRequested && (args.maxFrames == 0 || frames < args.maxFrames)) {
            // 串口握手节拍放在取帧之前：相机故障时状态机仍要推进，
            // 否则 F407 复位后永远等不到重绑。
            if (visionSender && handshake) {
                const auto now = linkMs();
                try {
                    visionSender->readStatus([&](const vision_link::F407Status& status) {
                        const std::int64_t rxUs = std::chrono::duration_cast<std::chrono::microseconds>(
                            Clock::now() - start).count();
                        ringMotionBuffer.push(status, rxUs);
                        if (!csvWriteDisabled && statusCsv.is_open()) {
                            statusCsv << rxUs << ',' << status.seq << ',' << static_cast<int>(status.hasV5) << ','
                                      << status.uptimeMs << ',' << status.yawMrad << ',' << status.gyroMradS << ','
                                      << static_cast<int>(status.motionFlags) << ',' << static_cast<int>(status.motionEpoch) << ','
                                      << status.omegaRefMradS << ',' << status.speedCmdMmps << ','
                                      << status.odomMm << ',' << status.speedMmps << '\n';
                            checkCsv(statusCsv);
                        }
                        if (status.hasSpeed) lastSpeedAtMs = now;
                        handshake->observe(status, now, [](std::uint32_t, std::uint32_t) {
                            // 每次重绑必须换新会话；用随机数避免与上一轮相同。
                            static std::random_device random;
                            std::uint32_t candidate = 0;
                            while (candidate == 0) {
                                candidate = (static_cast<std::uint32_t>(random()) << 1) ^
                                            static_cast<std::uint32_t>(random());
                            }
                            return candidate;
                        });
                    });
                    visionSender->setSession(handshake->session());
                    const bool debugSelected = handshake->status() &&
                        final_task::debugPostMode(*handshake->status());
                    if (debugSelected != debugPostMode) {
                        debugPostMode = debugSelected;
                        debugPost.reset();
                        resetVisionState();
                        if (debugSelected) resetSudokuState();
                    }
                    if (visionGateActive) {
                        const bool req = handshake->status().has_value() &&
                            ((handshake->status()->flags & vision_link::VisionRequest) != 0);
                        if (cameraEnabled.load(std::memory_order_relaxed) != req) {
                            cameraEnabled.store(req, std::memory_order_relaxed);
                            std::cerr << "[camera] F407 vision request -> "
                                      << (req ? "ON" : "OFF") << '\n';
                        }
                    }
                    // 新一轮自主发车（Autonomous 0->1）：清空数独锁存、求解结果与重发状态。
                    // 完赛停车后 F407 关会话触发的后台自动重绑（STOP 态会话切换）：
                    // 绝不清空已识别/已解出的数独结果（保留给裁判/仪表盘查看），
                    // 仅作废在途异步任务并清重发计时，防止把上一场的旧块发进新会话。
                    const bool autonomous = handshake->status() &&
                        handshake->status()->state == vision_link::F407State::Run &&
                        (handshake->status()->flags & vision_link::Autonomous);
                    const bool hasV3Status = handshake->status() && handshake->status()->hasV3;
                    const std::uint8_t statusSudokuEpoch = hasV3Status ? handshake->status()->sudokuEpoch : 0U;
                    const bool statusSudokuPause = autonomous && handshake->status() && handshake->status()->hasV4 &&
                        ((handshake->status()->activeFlags & vision_link::ActiveSudokuPause) != 0U);
                    if (tileReader) {
                        if (autonomous && !lastAutonomous) {
                            resetSudokuState();
                            lastLinkSession = handshake->session();
                            sudokuSession = handshake->session();
                            lastSudokuEpoch = statusSudokuEpoch;
                            lastSudokuPause = statusSudokuPause;
                        } else if (handshake->session() != lastLinkSession) {
                            const bool firstBind = (lastLinkSession == 0U);
                            lastLinkSession = handshake->session();
                            if (firstBind) {
                                sudokuSession = handshake->session();
                            } else if (!hasV3Status && !dashHasUniqueSolution) {
                                resetSudokuState();
                                sudokuSession = handshake->session();
                            } else {
                                stopSudokuResendAndWorkers();
                            }
                            lastSudokuEpoch = statusSudokuEpoch;
                            lastSudokuPause = statusSudokuPause;
                        } else if (autonomous && hasV3Status) {
                            if (statusSudokuEpoch != lastSudokuEpoch) {
                                /* F407 通知本场数独无解清空重扫（epoch 推进）：双端同步清空锁存/重发与异步任务。 */
                                lastSudokuEpoch = statusSudokuEpoch;
                                resetSudokuState();
                                if (args.status) {
                                    std::cout << "[sudoku] F407 rescan epoch=" << int(statusSudokuEpoch)
                                              << " pause=" << int(statusSudokuPause) << " -> reset" << std::endl;
                                }
                            } else if (lastSudokuPause && !statusSudokuPause) {
                                /* 倒回物理第 1 块结束，即将重新正面顺扫：若仍有残余锁存再兜底清空一次。 */
                                if (tileLatchedFlag[0] || tileLatchedFlag[1] || tileLatchedFlag[2] || tileLatchedFlag[3] ||
                                    dashHasSolution || dashHasUniqueSolution) {
                                    resetSudokuState();
                                }
                            }
                            lastSudokuPause = statusSudokuPause;
                        } else {
                            lastSudokuPause = false;
                        }
                    }
                    lastAutonomous = autonomous;
                    const std::string phase = handshake->phase(now);
                    if (phase != lastPhaseText) {
                        lastPhaseText = phase;
                        std::cerr << "[link] F407 state=" << phase
                                  << " session=0x" << std::hex << handshake->session() << std::dec;
                        if (handshake->status()) {
                            const auto& s = *handshake->status();
                            std::cerr << " accepted=" << s.accepted << " rejected=" << s.rejected
                                      << " bad=" << s.bad << " obs_age=" << s.obsAgeMs;
                        }
                        std::cerr << '\n';
                    }
                    if (handshake->helloDue(now)) {
                        visionSender->sendHello();
                        handshake->helloAttempted(now);
                        std::cerr << "[link] HELLO sent for session 0x" << std::hex
                                  << handshake->session() << std::dec << '\n';
                    }
                    if (now - lastCameraStatusMs >= vision_link::kCameraStatusPeriodMs) {
                        const auto decoded = lastDecodedMs.load(std::memory_order_relaxed);
                        visionSender->sendCameraStatus(cameraStreaming.load(std::memory_order_relaxed) &&
                                                       linkMs() - decoded <= vision_link::kMaxObservationAgeMs);
                        lastCameraStatusMs = now;
                    }
                } catch (const std::exception& ex) {
                    // 串口异常不得终止视觉进程：记录并继续，下一轮重试。
                    static std::string lastUartError;
                    if (lastUartError != ex.what()) {
                        lastUartError = ex.what();
                        std::cerr << "[link] UART error: " << ex.what() << '\n';
                    }
                }
            }
            if (visionGateActive && !cameraEnabled.load(std::memory_order_relaxed)) {
                debugPost.reset();
                lastTrackSent.reset();
                prevFrameStamp.reset();
                hasPrevExposureUs = false;
                nextStallLog = Clock::now() + std::chrono::milliseconds(200);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
            // 低延迟模式：只保留必要的数值处理，跳过调试图和数独识别。
            const bool lowLatency = handshake && handshake->lowLatency();
            options.renderDiagnostics = (args.show || !args.output.empty()) && !lowLatency;

            cv::Mat current;
            double sourceMs = 0;
            const auto waitStart = Clock::now();
            auto captureStart = waitStart; // 帧真实到达时刻（用于严格计算帧龄 freshness）。
            if (args.source == "--image") {
                if (frames > 0) break;
                current = image;
            } else if (args.source == "--camera") {
                std::unique_lock<std::mutex> lock(grabber.mutex);
                const bool ready = grabber.cv.wait_for(
                    lock, std::chrono::milliseconds(5), [&] {
                        return grabber.latestSeq > consumedCameraSeq ||
                               grabber.stop.load(std::memory_order_relaxed);
                    });
                if (!ready || grabber.latestSeq <= consumedCameraSeq || grabber.latestFrame.empty()) {
                    lock.unlock();
                    if (Clock::now() >= nextStallLog) {
                        nextStallLog = Clock::now() + std::chrono::seconds(1);
                        const auto lastDecode = lastDecodedMs.load();
                        std::cerr << "[camera] no new frame, last_decode_ms_ago="
                                  << linkMs() - lastDecode << '\n';
                    }
                    continue; // 无新帧时回到循环顶部继续推进串口握手与相机状态上报。
                }
                nextStallLog = Clock::now() + std::chrono::milliseconds(200);
                maxCameraGapMs = std::max(maxCameraGapMs, grabber.maxGrabGapMs);
                maxDecodeMs = std::max(maxDecodeMs, grabber.maxDecodeMs);
                grabber.maxGrabGapMs = grabber.maxDecodeMs = 0;
                current = std::move(grabber.latestFrame);
                captureStart = grabber.latestTimestamp;
                overwritten += grabber.latestSeq - consumedCameraSeq - 1;
                consumedCameraSeq = grabber.latestSeq;
                lock.unlock();
                sourceMs = std::chrono::duration<double, std::milli>(captureStart - start).count();
            } else {
                if (!capture.read(current) || current.empty()) break; // end of a decoded video
                sourceMs = capture.get(cv::CAP_PROP_POS_MSEC);
            }
            const auto frameReceived = Clock::now();
            // 只限制实车 TCP 预览刷新，控制、录像回放、本地显示不抽帧。
            options.tcpPreviewDue = args.tcp && (args.source != "--camera" ||
                (!lowLatency && frameReceived >= nextTcpPreview && frameReceived >= previewResume));
            if (options.tcpPreviewDue) nextTcpPreview = frameReceived + std::chrono::milliseconds(80);
            const auto t0 = frameReceived;
            // 传入实车真实帧间隔（秒），确保 30fps / 60fps 下环岛/十字/绕障状态机时间尺度完全一致。
            if (args.source == "--camera" && prevFrameStamp) {
                const float realDt = static_cast<float>(std::chrono::duration<double>(captureStart - *prevFrameStamp).count());
                if (!debugPostMode && realDt > 0.030f) {
                    options.tcpPreviewDue = false;
                    previewResume = frameReceived + std::chrono::milliseconds(500);
                }
                maxFrameGapMs = std::max(maxFrameGapMs, realDt * 1000.0);
                options.frameDtSec = std::clamp(realDt, 0.008f, 0.080f);
            } else {
                options.frameDtSec = 0.f;
            }
            if (args.source == "--camera") {
                prevFrameStamp = captureStart;
            }
            options.ringSpeedMps = 0.f;
            options.ringSpeedKnown = false;
            options.speedCmdMps = 0.f;
            options.speedCmdKnown = false;
            options.gyroRateRadSec = 0.f;
            options.gyroRateValid = false;
            options.ringMotion = {};
            const std::int64_t arrivalUs = (args.source == "--camera")
                ? std::chrono::duration_cast<std::chrono::microseconds>(captureStart - start).count()
                : static_cast<std::int64_t>(std::llround(sourceMs * 1000.0));
            const std::int64_t camDelayUs = static_cast<std::int64_t>(std::llround(args.cameraDelayMs * 1000.0));
            const std::int64_t exposureUs = std::max<std::int64_t>(0, arrivalUs - camDelayUs);
            options.imageTimestampUs = (args.source == "--camera") ? exposureUs : -1;
            if (args.source == "--camera" && !ringMotionBuffer.empty()) {
                if (hasPrevExposureUs) {
                    options.ringMotion = ringMotionBuffer.delta(prevExposureUs, exposureUs);
                    if (options.ringMotion.valid) {
                        options.ringSpeedMps = options.ringMotion.speedMps;
                        options.ringSpeedKnown = true;
                        options.gyroRateRadSec = options.ringMotion.gyroRateRadSec;
                        options.gyroRateValid = options.ringMotion.gyroFresh;
                    }
                } else {
                    // 首帧先锚定，不跨未知起点补算。
                    (void)ringMotionBuffer.delta(exposureUs, exposureUs);
                }
            }
            if (args.source == "--camera") {
                prevExposureUs = exposureUs;
                hasPrevExposureUs = true;
            }
            options.lap = 0;
            options.sudokuZoneActive = false;
            bool f407SudokuActive = false;
            bool f407SudokuPause = false;
            float activeLookahead = args.lookaheadPx;
            float activeRingLookahead = args.ringLookaheadPx;
            const bool f407HasStatus = handshake && handshake->status().has_value();
            const bool f407HasV3 = f407HasStatus && handshake->status()->hasV3;
            const bool f407Autonomous = f407HasStatus &&
                handshake->status()->state == vision_link::F407State::Run &&
                (handshake->status()->flags & vision_link::Autonomous) != 0;
            const bool f407FinishPending = f407HasStatus &&
                (handshake->status()->flags & vision_link::FinishPending) != 0;
            const std::uint8_t ackedMask = f407HasV3 ? static_cast<std::uint8_t>(handshake->status()->tileMask & 0x0FU) : 0U;
            if (f407HasStatus) {
                const auto& st = *handshake->status();
                if (!options.ringSpeedKnown && st.hasSpeed && linkMs() - lastSpeedAtMs <= 2 * vision_link::kStatusPeriodMs) {
                    options.ringSpeedMps = static_cast<float>(st.speedMmps) * 0.001f;
                    options.ringSpeedKnown = true;
                }
                if (st.hasV5) {
                    // 规划车速比瞬时车速更适合估算刹车距离（加速过程中也能提前看到弯）。
                    options.speedCmdMps = std::clamp(
                        static_cast<float>(st.speedCmdMmps) * 0.001f, 0.f, 3.5f);
                    options.speedCmdKnown = true;
                }
                if (st.hasV3) {
                    options.lap = f407Autonomous ? st.lap : 0;
                    if (sudokuSession == handshake->session()) dashAckedMask = static_cast<std::uint8_t>(st.tileMask & 0x0FU);
                }
                if (st.hasV4) {
                    const bool isLap2 = (options.lap >= 2);
                    const std::uint16_t basePx = isLap2 ? st.lap2LookaheadPx : st.lap1LookaheadPx;
                    const std::uint16_t ringPx = isLap2 ? st.lap2RingLookaheadPx : st.lap1RingLookaheadPx;
                    if (basePx > 0) activeLookahead = static_cast<float>(basePx);
                    if (ringPx > 0) activeRingLookahead = static_cast<float>(ringPx);
                    f407SudokuPause = f407Autonomous &&
                        (st.activeFlags & vision_link::ActiveSudokuPause) != 0;
                    const bool localSudokuVisible = (f407Autonomous && options.lap >= 2 &&
                        !f407SudokuPause && (st.tileMask & 0x0FU) != 0x0FU &&
                        lastTagZone.visible && linkMs() - lastTagZoneMs <= 350);
                    f407SudokuActive = f407Autonomous &&
                        (st.activeFlags & vision_link::ActiveSudokuZone) != 0;
                    options.sudokuZoneActive = f407SudokuActive || localSudokuVisible;
                    if (options.sudokuZoneActive && st.sudokuLookaheadPx > 0) {
                        activeLookahead = static_cast<float>(st.sudokuLookaheadPx);
                    }
                }
            }
            options.lookaheadPx = activeLookahead;
            options.ringLookaheadPx = activeRingLookahead;
            // 空场不接收/发送 Tag、数字块或旧会话重发，保留真实 tileMask。
            if (debugPostMode) f407SudokuPause = true;
            /* 数独门控：
             * - 没有 --vision-uart（离线回放）：允许，便于台架测试；
             * - 接了 UART 但 F407 还没发 STATUS：不跑。Zero 3 上 ArUco+MLP 很吃 CPU，
             *   台架/启动阶段不应把主循迹拖到 10 fps；
             * - STATUS v3+：仅在自主比赛运行中（RUN+Autonomous）且 lap>=2 跑，
             *   完赛停车（STOP）后即使旧固件仍报 lap=2 也绝不重新开启数独；
             * - F407 无解倒回物理第 1 块期间（ActiveSudokuPause）暂停识别与发包，保持双边视觉居中倒车；
             * - 本场已唯一解算成功且 F407 已 ACK(0x0F) 后直接锁定停止扫描，
             *   避免过第 3 条斑马线再次看到数独板时重复识别或覆盖已有答案。 */
            const auto statusAge = linkMs() - lastSpeedAtMs;
            const bool findPost = f407HasStatus && final_task::findingPost(*handshake->status(), statusAge);
            const int captureTile = f407HasStatus ? final_task::captureTile(*handshake->status(), statusAge) : -1;
            const bool sudokuSolvedAndAcked = handshake &&
                !f407SudokuPause &&
                (findPost || (dashHasUniqueSolution && (!f407HasV3 || ackedMask == 0x0FU)));
            const bool sudokuLapOk = !handshake ||
                (f407HasStatus &&
                 !f407SudokuPause &&
                 !sudokuSolvedAndAcked &&
                 (!f407HasV3 || (f407Autonomous && options.lap >= 2)));
            sudokuMsLast = 0.0;
            // 数独直道只找 Tag，省掉颜色全图扫描。解题后找桩必须使用本帧距离。
            options.enableObstacle = args.enableObstacle && (!f407SudokuActive || findPost);
            options.obstacleEvery = findPost ? 1 : args.obstacleEvery;
            FrameResult result;
            if (debugPostMode) {
                const auto now = linkMs();
                if (vision_link::maySendBusiness(*handshake)) {
                    result = debugPost.process(current, options.vehiclePoint,
                        options.renderDiagnostics || options.tcpPreviewDue, *handshake->status(),
                        handshake->statusAgeMs(now), now);
                } else {
                    debugPost.reset();
                }
            } else {
                result = img_handle(current, false, options);
            }
            if (findPost && !result.obstaclesStale && result.obstacles.hasPrimary) {
                const auto& post = result.obstacles.primary;
                if (post.onTrack && post.stable && post.distanceValid) {
                    if (post.color == obstacle::Color::Yellow) {
                        result.wireObservation.element = vision_link::Element::YellowObstacle;
                        if (result.wireObservation.confidence == 0)
                            result.wireObservation.confidence = vision_link::confidencePermille(post.confidence);
                    } else if (post.color == obstacle::Color::Green) {
                        result.wireObservation.element = vision_link::Element::GreenObstacle;
                        if (result.wireObservation.confidence == 0)
                            result.wireObservation.confidence = vision_link::confidencePermille(post.confidence);
                    }
                    final_task::postPosition(result.wireObservation, post.forwardDistanceMm, post.lateralOffsetMm);
                }
            }
            // 第二圈数独区：4 块物理摆放顺序任意（严禁硬编码 Tag 0/1 优先或按编号阻塞），
            // 上报 Tag 优先级：1) 任意未确认块中距离车体最近（画面底端 y 最大、同块优先近端奇数 Tag）的 Tag；
            //                  2) 若画面只剩已确认块，也上报最近的一个，告知 F407“前方仍在数独区内，不触发 0.50 m 盲前倒车”！
            // 全部 4/4 子块均获 F407 ACK（ackedMask == 0x0F）或无解回退暂停（f407SudokuPause）时停止发射 Tag。
            sudoku::TagZone reportTagZone = lastTagZone;
            if (f407Autonomous && options.lap >= 2 && !f407SudokuPause && ackedMask != 0x0FU &&
                linkMs() - dashTagsAtMs <= 180 && !dashTagIds.empty()) {
                std::array<sudoku::TagZone, 4> bestPerTile{};
                std::array<bool, 4> tileHasOdd{};
                for (std::size_t i = 0; i < dashTagIds.size() && i < dashTagCorners.size() && i < dashTagSizes.size(); ++i) {
                    const int id = dashTagIds[i];
                    const auto& quad = dashTagCorners[i];
                    if (id < 0 || id > 7 || quad.size() != 4) continue;
                    const std::size_t tileIdx = static_cast<std::size_t>(id / 2);
                    const float sz = dashTagSizes[i];
                    const bool isOdd = (id & 1) != 0;
                    std::array<cv::Point2f, 4> pts{quad[0], quad[1], quad[2], quad[3]};
                    std::sort(pts.begin(), pts.end(), [](const cv::Point2f& a, const cv::Point2f& b) {
                        return a.y < b.y;
                    });
                    const cv::Point2f bottom = (pts[2] + pts[3]) * 0.5f;
                    auto& cur = bestPerTile[tileIdx];
                    if (!cur.visible || (isOdd && !tileHasOdd[tileIdx]) ||
                        (isOdd == tileHasOdd[tileIdx] &&
                         (bottom.y > cur.bottomCenter.y || (bottom.y == cur.bottomCenter.y && sz > cur.pixelSize)))) {
                        cur = sudoku::TagZone{true, id, sz, bottom};
                        tileHasOdd[tileIdx] = isOdd;
                    }
                }
                sudoku::TagZone pUnconf{}, pConf{};
                for (std::size_t t = 0; t < 4; ++t) {
                    const auto& cand = bestPerTile[t];
                    if (!cand.visible) continue;
                    const bool unconfirmed = (ackedMask & (1U << t)) == 0U;
                    auto& dst = unconfirmed ? pUnconf : pConf;
                    if (!dst.visible ||
                        cand.bottomCenter.y > dst.bottomCenter.y ||
                        (cand.bottomCenter.y == dst.bottomCenter.y && cand.pixelSize > dst.pixelSize)) {
                        dst = cand;
                    }
                }
                if (pUnconf.visible) reportTagZone = pUnconf;
                else if (pConf.visible) reportTagZone = pConf;
            }
            const bool allowTagOverride =
                (result.wireObservation.element == vision_link::Element::None) ||
                (f407SudokuActive &&
                 (result.wireObservation.element == vision_link::Element::Cross ||
                  result.wireObservation.element == vision_link::Element::Ring));
            if (f407Autonomous && options.lap >= 2 && !f407SudokuPause && ackedMask != 0x0FU && reportTagZone.visible &&
                linkMs() - lastTagZoneMs <= 180 && allowTagOverride) {
                result.wireObservation.element = vision_link::Element::Tag;
                result.wireObservation.tagId = static_cast<std::uint8_t>(reportTagZone.id);
                result.wireObservation.confidence = 800;
                result.wireObservation.validMask &= ~vision_link::DistanceValid;
                result.wireObservation.distanceMm = 0;
                const int tx = std::clamp(static_cast<int>(std::lround(reportTagZone.bottomCenter.x)),
                                          0, config::kInputWidth - 1);
                const int ty = std::clamp(static_cast<int>(std::lround(reportTagZone.bottomCenter.y)),
                                          0, config::kInputHeight - 1);
                const float bx = UndistInverseMapW[ty][tx];
                const float by = UndistInverseMapH[ty][tx];
                if (std::isfinite(bx) && std::isfinite(by)) {
                    const float fwdMm = (options.vehiclePoint.y - by) * (config::kMetersPerPixel * 1000.f);
                    if (fwdMm >= -40.f && fwdMm <= 2500.f) {
                        const float travel = options.ringSpeedKnown ?
                            options.ringSpeedMps * static_cast<float>(linkMs() - lastTagZoneMs) : 0.f;
                        result.wireObservation.distanceMm = static_cast<std::uint16_t>(
                            std::clamp(std::lround(fwdMm - travel), 1l, 2500l));
                        result.wireObservation.validMask |= vision_link::DistanceValid;
                    }
                }
            }
            const auto frameReady = Clock::now();
            const double ms = std::chrono::duration<double, std::milli>(frameReady - t0).count();
            processTotalMs += ms;
            maxProcessingMs = std::max(maxProcessingMs, ms);
            maxReadyAgeMs = std::max(maxReadyAgeMs,
                std::chrono::duration<double, std::milli>(frameReady - captureStart).count());
            if (ms > 20.0) {
                ++over20ms;
                previewResume = frameReady + std::chrono::milliseconds(500);
            }
            valid += result.pursuit.valid;
            if (visionSender && handshake) {
                // 超时就跳过本帧，绝不把实际 >200ms 的旧图伪装成 200ms。
                // --camera-delay-ms 是标定的“曝光→帧到达”延迟：把它并入 AGE，
                // F407 的斑马线/位姿延迟补偿才会按真实曝光时刻回推，而不是只到帧到达。
                const double imageAgeMs =
                    std::chrono::duration<double, std::milli>(Clock::now() - captureStart).count() +
                    ((args.source == "--camera") ? static_cast<double>(args.cameraDelayMs) : 0.0);
                const auto freshness = vision_link::checkFreshness(imageAgeMs);
                // 只有已绑定（或显式 legacy 兜底）才发 TYPE=1；
                // 注意 STATUS 断流时仍保持已绑定会话继续发送，不中断比赛。
                const bool staleDebug = debugPostMode && (!freshness.send || freshness.ageMs > 100 ||
                    !final_task::debugPostRequested(*handshake->status(), handshake->statusAgeMs(linkMs())));
                if (staleDebug) {
                    debugPost.reset();
                    result.wireObservation = {};
                    ++uartStale;
                } else if (freshness.send && vision_link::maySendBusiness(*handshake)) {
                    if (safeUartCall([&] { visionSender->sendTrack(freshness.ageMs, result.wireObservation); })) {
                        ++uartSent;
                        const auto sentAt = Clock::now();
                        if (lastTrackSent) maxSendGapMs = std::max(maxSendGapMs,
                            std::chrono::duration<double, std::milli>(sentAt - *lastTrackSent).count());
                        lastTrackSent = sentAt;
                    } else ++sendErrors;
                } else if (!freshness.send) ++uartStale;
            }
            // 数独识别：
            // - 实时相机模式 (--camera)：在独立后台核心异步执行，主线程零阻塞投递并收割结果，
            //   主循迹牢牢锁定 50~60 FPS、串口 obs_age 保持 ~20ms，彻底消除 LOW_LATENCY；
            // - 离线图片/视频模式：保持同步逐帧确定性执行，确保 CSV 与逐帧回放严格对齐。
            auto handleSudokuBatch = [&](const AsyncSudokuBatch& batch) {
                if (batch.generation != sudokuGeneration.load(std::memory_order_relaxed)) return;
                if (sudokuSolvedAndAcked || f407SudokuPause) return;
                if (handshake && f407HasV3 && !f407Autonomous && !f407FinishPending) return;
                // 主线程只使用批次快照，不直接读 tileReader，避免与异步 worker 竞争。
                tileLatchedFlag = batch.latched;
                tileLatchedCopy = batch.latchedCells;
                dashPreview.fill(0);
                for (int t = 0; t < 4; ++t) {
                    const auto slot = static_cast<std::size_t>(t);
                    const auto& st = batch.states[slot];
                    tileLocalizedFlag[slot] = st.localized;
                    const int baseR = t >= 2 ? 3 : 0;
                    const int baseC = (t % 2 == 1) ? 3 : 0;
                    if (tileLatchedFlag[slot]) {
                        for (int r = 0; r < 3; ++r)
                            for (int c = 0; c < 3; ++c)
                                dashPuzzle[static_cast<std::size_t>((baseR + r) * 6 + baseC + c)] =
                                    tileLatchedCopy[slot][static_cast<std::size_t>(r * 3 + c)];
                    } else if (st.localized) {
                        for (int r = 0; r < 3; ++r) {
                            for (int c = 0; c < 3; ++c) {
                                const auto ci = static_cast<std::size_t>(r * 3 + c);
                                if (st.recognized[ci] && st.cells[ci] >= 1 && st.cells[ci] <= 6) {
                                    dashPreview[static_cast<std::size_t>((baseR + r) * 6 + baseC + c)] = st.cells[ci];
                                }
                            }
                        }
                    }
                }
                if (batch.hasConfirmedBoard && (!dashHasUniqueSolution || batch.confirmedBoard != dashSolvedBoard)) {
                    dashPuzzle = batch.confirmedBoard;
                    dashSolvedBoard = batch.confirmedBoard;
                    auto uniqueSolved = batch.confirmedBoard;
                    if (sudoku::solveUnique(uniqueSolved)) {
                        dashSolution = uniqueSolved;
                        dashHasSolution = true;
                        dashHasUniqueSolution = true;
                    } else {
                        auto anySolved = batch.confirmedBoard;
                        if (sudoku::solve(anySolved)) {
                            dashSolution = anySolved;
                            dashHasSolution = true;
                        } else {
                            dashSolution.fill(0);
                            dashHasSolution = false;
                        }
                        dashHasUniqueSolution = false;
                    }
                }
                dashTagIds = batch.ids;
                dashTagCorners = batch.corners;
                dashTagSizes = batch.sizes;
                dashTagsAtMs = batch.capturedAt > linkStart ? static_cast<std::uint64_t>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(batch.capturedAt - linkStart).count()) : 0U;
                lastTagZone = batch.zone;
                lastTagZoneMs = dashTagsAtMs;
                sudokuMsLast = batch.elapsedMs;
                dashSudokuMs = batch.elapsedMs;
                for (const auto& tile : batch.confirmed) {
                    const auto age = std::chrono::duration<double, std::milli>(Clock::now() - batch.capturedAt).count();
                    // TYPE=2 不受 200 ms 处理年龄限制；离线回放没有发送器时 sent 恒为 false。
                    const bool sendable = visionSender && handshake &&
                        !f407SudokuPause &&
                        vision_link::maySendBusiness(*handshake) &&
                        (!f407HasV3 || f407Autonomous || f407FinishPending) &&
                        (sudokuSession == 0U || sudokuSession == handshake->session());
                    if (sendable) {
                        if (safeUartCall([&] {
                            visionSender->sendTile(static_cast<std::uint16_t>(std::min(age, 65535.0)),
                                                   tile.index, tile.cells);
                        })) {
                            const auto slot = static_cast<std::size_t>(tile.index);
                            tileResendCount[slot] = 1U;
                            tileUpgradeResends[slot] = 2U;
                            tileNextResendMs[slot] = static_cast<std::uint32_t>(linkMs()) + 250U;
                        }
                    }
                    if (args.status) {
                        std::cout << "[sudoku] tile=" << int(tile.index) << " cells=";
                        for (auto v : tile.cells) std::cout << int(v);
                        std::cout << " age_ms=" << age << " sent=" << sendable << std::endl;
                    }
                    if (!csvWriteDisabled && sudokuCsv.is_open()) {
                        sudokuCsv << batch.frameIndex << ',' << int(tile.index);
                        for (auto v : tile.cells) sudokuCsv << ',' << int(v);
                        sudokuCsv << ',' << age << ',' << sendable << '\n';
                        checkCsv(sudokuCsv);
                    }
                }
                if (args.status) {
                    std::string idText = "tags=";
                    const auto& ids = batch.ids;
                    if (ids.empty()) idText += "none";
                    else for (std::size_t i = 0; i < ids.size(); ++i)
                        idText += (i ? "," : "") + std::to_string(ids[i]);
                    if (idText != lastTagText) {
                        lastTagText = idText;
                        std::cout << "[sudoku] " << idText
                                  << (ids.empty() ? " (no AprilTag 36h11 detected)" : "");
                        if (!ids.empty()) {
                            std::cout << " sizes_px=";
                            const auto& sizes = batch.sizes;
                            for (std::size_t i = 0; i < sizes.size(); ++i)
                                std::cout << (i ? "," : "") << static_cast<int>(sizes[i]);
                        }
                        std::cout << std::endl;
                        for (int tile = 0; tile < 4; ++tile) {
                            const int a = tile * 2, b = a + 1;
                            const bool hasA = std::find(ids.begin(), ids.end(), a) != ids.end();
                            const bool hasB = std::find(ids.begin(), ids.end(), b) != ids.end();
                            if (hasA != hasB)
                                std::cout << "[sudoku] tile" << tile << " needs tags " << a << '+' << b
                                          << " but only " << (hasA ? a : b) << " is visible"
                                          << std::endl;
                        }
                    }
                    for (int tile = 0; tile < 4; ++tile) {
                        const auto& sig = batch.signatures[static_cast<std::size_t>(tile)];
                        const auto& s = batch.states[static_cast<std::size_t>(tile)];
                        if (sig == lastSudokuSignature[static_cast<std::size_t>(tile)]) continue;
                        lastSudokuSignature[static_cast<std::size_t>(tile)] = sig;
                        std::cout << "[sudoku] tile" << tile << ' '
                                  << (s.localized ? "found" : "missing")
                                  << " cells=" << sudoku::TileReader::cellsText(s)
                                  << " conf=" << s.confidence
                                  << " streak=" << s.streak << '/' << tileReader->confirmationFrames()
                                  << (s.confirmed ? " confirmed" : "")
                                  << " [" << s.reason << "]" << std::endl;
                    }
                    if (batch.hasConfirmedBoard && (!sudokuPrinted || batch.confirmedBoard != lastPrintedBoard)) {
                        sudokuPrinted = true;
                        lastPrintedBoard = batch.confirmedBoard;
                        std::cout << "[sudoku] puzzle:" << std::endl;
                        for (int r = 0; r < 6; ++r) {
                            std::cout << "  ";
                            for (int c = 0; c < 6; ++c) {
                                const auto v = batch.confirmedBoard[r * 6 + c];
                                std::cout << (v == 0 ? '.' : static_cast<char>('0' + v)) << ' ';
                            }
                            std::cout << std::endl;
                        }
                        auto answer = batch.confirmedBoard;
                        if (sudoku::solve(answer)) {
                            std::cout << "[sudoku] solution:" << std::endl;
                            for (int r = 0; r < 6; ++r) {
                                std::cout << "  ";
                                for (int c = 0; c < 6; ++c) std::cout << static_cast<char>('0' + answer[r * 6 + c]) << ' ';
                                std::cout << std::endl;
                            }
                        } else {
                            std::cout << "[sudoku] solver: no solution for the recognized board (check digits/rotation)"
                                      << std::endl;
                        }
                    }
                }
                reportSudokuMs += batch.elapsedMs;
                ++reportSudokuRuns;
            };
            // 非数独区掉帧时只降低后台预搜索频率，进入数独区后仍按每帧投递。
            const bool underLoad = asyncSudokuEnabled && (lowLatency || frameReady < previewResume);
            const int sudokuEveryEff = (f407SudokuActive && !f407SudokuPause) ? 1 :
                (underLoad ? std::max(4, args.sudokuEvery) : args.sudokuEvery);
            if (asyncSudokuEnabled) {
                std::deque<AsyncSudokuBatch> readyBatches;
                {
                    std::lock_guard<std::mutex> lock(sudokuWorker.mutex);
                    if (!sudokuWorker.results.empty()) readyBatches.swap(sudokuWorker.results);
                    if (sudokuLapOk && frames % sudokuEveryEff == 0 &&
                        !sudokuWorker.busy && !sudokuWorker.hasPending) {
                        // 采集线程每次 retrieve 到新的 Mat，引用计数保活即可。
                        sudokuWorker.pendingFrame = current;
                        sudokuWorker.pendingStamp = captureStart;
                        sudokuWorker.pendingFrameIndex = frames;
                        sudokuWorker.pendingHotZone = f407SudokuActive;
                        sudokuWorker.pendingExpectedTile = captureTile;
                        sudokuWorker.pendingDigits = !handshake || captureTile >= 0;
                        sudokuWorker.hasPending = true;
                        sudokuWorker.cv.notify_one();
                    }
                }
                for (const auto& batch : readyBatches) handleSudokuBatch(batch);
            } else if (sudokuLapOk && tileReader && frames % sudokuEveryEff == 0) {
                const auto sudokuStart = Clock::now();
                AsyncSudokuBatch batch;
                batch.capturedAt = captureStart;
                batch.frameIndex = frames;
                batch.generation = sudokuGeneration.load(std::memory_order_relaxed);
                batch.confirmed = tileReader->readAll(current, sudoku::Config{}, f407SudokuActive,
                                                      -1, !handshake || captureTile >= 0, captureTile);
                batch.elapsedMs = std::chrono::duration<double, std::milli>(Clock::now() - sudokuStart).count();
                batch.ids = tileReader->lastIds();
                batch.corners = tileReader->lastCorners();
                batch.sizes = tileReader->lastSizes();
                for (int t = 0; t < 4; ++t) {
                    batch.states[static_cast<std::size_t>(t)] = tileReader->state(t);
                    batch.signatures[static_cast<std::size_t>(t)] = tileReader->signature(t);
                    batch.latched[static_cast<std::size_t>(t)] = tileReader->tileLatched(t);
                    batch.latchedCells[static_cast<std::size_t>(t)] = tileReader->latchedCells(t);
                }
                batch.hasConfirmedBoard = tileReader->confirmedBoard(batch.confirmedBoard);
                batch.zone = tileReader->tagZone();
                handleSudokuBatch(batch);
            }
            // TYPE=2 周期重发：已确认块每 500 ms 重发一次，直到 F407 STATUS v3 的 tile_mask 确认。
            // 旧 F407（只发 v2）没有 tile_mask，按次数上限停止，不会无限刷。
            // 仅在当前比赛会话仍处于自主运行或完赛收尾窗内才允许重发，绝不把上一场旧块发进新会话。
            const bool sudokuResendAllowed = visionSender && handshake &&
                !f407SudokuPause &&
                vision_link::maySendBusiness(*handshake) &&
                (!f407HasV3 || f407Autonomous || f407FinishPending) &&
                (sudokuSession == 0U || sudokuSession == handshake->session());
            if (sudokuResendAllowed) {
                const std::uint8_t acked = ackedMask;
                const std::uint32_t nowMs = static_cast<std::uint32_t>(linkMs());
                for (int i = 0; i < 4; ++i) {
                    const auto slot = static_cast<std::size_t>(i);
                    if (!tileLatchedFlag[slot]) continue;
                    const bool isAcked = (acked & (1U << i)) != 0U;
                    if (isAcked && tileUpgradeResends[slot] == 0U) { tileNextResendMs[slot] = 0U; continue; }
                    /* ack 丢失/对端重开后 tile_mask 会掉回 0；next=0 表示“立即补发”。 */
                    if (tileNextResendMs[slot] == 0U) tileNextResendMs[slot] = nowMs;
                    if (nowMs >= tileNextResendMs[slot] && (tileUpgradeResends[slot] > 0U || tileResendCount[slot] < 10U)) {
                        if (safeUartCall([&] {
                            visionSender->sendTile(0U, static_cast<std::uint8_t>(i), tileLatchedCopy[slot]);
                        })) {
                            if (tileUpgradeResends[slot] > 0U) --tileUpgradeResends[slot];
                            if (!isAcked) ++tileResendCount[slot];
                        }
                        tileNextResendMs[slot] = nowMs + (tileUpgradeResends[slot] > 0U ? 250U : 500U);
                    }
                }
            }
            ++reportFrames;
            reportValid += result.pursuit.valid;
            reportCaptureMs += std::chrono::duration<double, std::milli>(frameReceived - waitStart).count();
            reportProcessingMs += ms;
            if (options.tcpPreviewDue) {
                remote.imshow("Camera", current);
                if (debugPostMode && !result.overlay.empty()) {
                    remote.imshow("pov", result.overlay);
                    remote.imshow("obstacles", result.overlay);
                }
            }
            // 仅当上位机 TCP 订阅了 maze/dashboard/hud/sim 或本地开启 --show 时，合成 1000x528 仿真级复合仪表盘；
            // 无客户端连接且无本地显示时零拷贝、零绘制开销，不影响正式 60fps 跑图。
            const bool wantTcpDash = options.tcpPreviewDue && (remote.wants("maze") || remote.wants("dashboard") ||
                remote.wants("hud") || remote.wants("sim"));
            cv::Mat dash;
            if (wantTcpDash || args.show) {
                debug_draw::DashboardTelemetry dt;
                dt.fps = (dashFps > 0.1) ? dashFps : (ms > 0.1 ? 1000.0 / ms : 0.0);
                dt.processingMs = ms;
                dt.sudokuAsyncMs = dashSudokuMs;
                dt.linkPhase = handshake ? handshake->phase(linkMs()) : "STANDALONE";
                dt.lap = options.lap;
                if (handshake && handshake->status() && handshake->status()->hasV3) {
                    dt.odomM = static_cast<float>(handshake->status()->odomMm) * 0.001f;
                    dt.f407TileMask = (sudokuSession == handshake->session())
                        ? handshake->status()->tileMask : dashAckedMask;
                }
                dt.speedMps = options.ringSpeedMps;
                dt.speedKnown = options.ringSpeedKnown;
                dt.recSpeedMps = result.recommendedSpeedMps;
                dt.pathName = result.selectedSide;
                dt.ring = result.ring;
                dt.cross = result.cross;
                dt.ppValid = result.pursuit.valid;
                dt.ppCurvature = result.pursuit.curvature;
                dt.ppSteerDeg = result.pursuit.steeringDegrees;
                dt.wire = result.wireObservation;
                dt.zebraLaps = result.zebra.lapCount;
                dt.zebraConfirmed = result.zebra.confirmed;
                dt.zebraEarlyDecel = result.zebra.earlyDecel;
                dt.zebraFarMm = result.zebra.farDistanceValid
                    ? result.zebra.farDistanceMm : result.zebra.forwardDistanceMm;
                if (result.obstacles.hasPrimary) {
                    dt.obsColor = obstacle::colorName(result.obstacles.primary.color);
                    dt.obsStable = result.obstacles.primary.stable;
                    dt.obsDistMm = result.obstacles.primary.forwardDistanceMm;
                }
                dt.sudokuEnabled = tileReader.has_value() && !debugPostMode;
                dt.tileLatched = tileLatchedFlag;
                dt.tileLocalized = tileLocalizedFlag;
                dt.puzzle = dashPuzzle;
                dt.previewPuzzle = dashPreview;
                dt.solution = dashSolution;
                dt.hasSolution = dashHasSolution;
                if (linkMs() - dashTagsAtMs <= 400) {
                    dt.visibleTagIds = dashTagIds;
                    dt.visibleTagCorners = dashTagCorners;
                }
                dash = debug_draw::composeSimDashboard(result.overlay, result.birdImage, dt);
                if (wantTcpDash) {
                    remote.imshow("maze", dash);
                    remote.imshow("dashboard", dash);
                    remote.imshow("hud", dash);
                    remote.imshow("sim", dash);
                }
            }
            // 阶段 4：记录结构化逐帧指标并按指定间隔保存输入和中间结果，
            // 这样既能定位某帧误检，也能控制长录像占用空间。
            if (!csvWriteDisabled && csv.is_open()) {
                csv << frames << ',' << sourceMs << ',' << arrivalUs << ',' << exposureUs << ',' << ms << ','
                    << (args.mode == TrackMode::Hsv ? "hsv" : "gray") << ','
                    << result.seedFound << ',' << result.seedY << ',' << result.blueSupport << ','
                    << result.leftPoints << ',' << result.rightPoints << ','
                    << static_cast<int>(result.cross) << ',' << bird::ringStateName(result.ring) << ','
                    << result.selectedSide << ',' << result.previewFound << ',' << result.pursuit.valid << ','
                    << result.pursuit.lateralError << ',' << result.pursuit.curvature << ','
                    << result.pursuit.steeringDegrees << ',' << task::gapPhaseName(result.gap.phase) << ','
                    << task::gapFaultName(result.gap.fault) << ',' << result.gap.distanceFromEntryM << ','
                    << result.gap.useHeadingHold << ',' << result.gap.holdLastSteering << ','
                    << result.gap.suggestedSpeedMps << ',' << result.obstacles.candidates.size();
                if (result.obstacles.hasPrimary) {
                    const auto& d = result.obstacles.primary;
                    csv << ',' << obstacle::colorName(d.color) << ',' << d.center.x << ',' << d.center.y
                        << ',' << d.areaPx << ',' << d.confidence << ',' << d.stable;
                } else {
                    csv << ",NONE,0,0,0,0,0";
                }
                const auto& event = result.obstacleEvent;
                csv << ',' << event.eventId << ',' << obstacle_task::phaseName(event.phase) << ','
                    << obstacle_task::actionName(event.action) << ',' << obstacle::colorName(event.color) << ','
                    << event.centerPx.x << ',' << event.centerPx.y << ',' << event.confidence << ','
                    << event.commandValid << ',' << event.fault;
                const auto& wire = result.wireObservation;
                const std::uint8_t statusTileMask =
                    (handshake && handshake->status() && handshake->status()->hasV3)
                    ? handshake->status()->tileMask : 0U;
                csv << ',' << wire.validMask << ',' << wire.curvatureMilli << ',' << wire.confidence
                    << ',' << static_cast<int>(wire.element) << ',' << wire.distanceMm
                    << ',' << result.zebra.forwardDistanceMm << ',' << result.zebra.farDistanceMm
                    << ',' << result.zebra.confirmed << ',' << sudokuMsLast
                    << ',' << static_cast<int>(statusTileMask)
                    << ',' << result.ringYawSource << ',' << result.ringAccumYawDeg << '\n';
                checkCsv(csv);
            }
            if (!args.output.empty() && !imageSaveDisabled && frames % args.saveEvery == 0) {
                const std::string prefix = cv::format("%06d_", frames);
                auto save = [&](const char* suffix, const cv::Mat& picture) {
                    if (imageSaveDisabled || picture.empty()) return;
                    try {
                        if (cv::imwrite((fs::path(args.output) / (prefix + suffix + ".png")).string(), picture)) return;
                    } catch (const std::exception&) {
                        if (!liveCamera) throw;
                    }
                    if (!liveCamera) throw std::runtime_error("Image write failed");
                    imageSaveDisabled = true;
                    std::cerr << "[warn] Image write failed (disk full?): disabling further PNG saves; vision continues running\n";

                };
                save("input", current); save("mask", result.mask); save("blue", result.blueMask);
                save("edges", result.overlay); save("bird", result.birdImage); save("obstacles", result.obstacles.overlay);

            }
            ++frames;
            // 每秒报告实际循环帧率、采集等待和算法耗时，便于 Zero 3 上定位瓶颈。
            const auto reportNow = Clock::now();
            const double reportSeconds = std::chrono::duration<double>(reportNow - reportStart).count();
            const bool periodicReport = reportSeconds >= 1.0;
            if (args.status && (frames == 1 || periodicReport || result.ring != previousRing))
                printVisionStatus(frames - 1, result, options);
            previousRing = result.ring;
            if (periodicReport) {
                dashFps = reportFrames / reportSeconds;
                if (reportSudokuRuns > 0) dashSudokuMs = reportSudokuMs / reportSudokuRuns;
                std::cout << "fps=" << dashFps
                          << " capture_ms=" << reportCaptureMs / reportFrames
                          << " processing_ms=" << reportProcessingMs / reportFrames
                          << " proc_max_ms=" << maxProcessingMs << " over20ms=" << over20ms
                          << " gap_max_ms=" << maxFrameGapMs << " overwritten=" << overwritten
                          << " grab_gap_max_ms=" << maxCameraGapMs << " decode_max_ms=" << maxDecodeMs
                          << " tx_gap_max_ms=" << maxSendGapMs << " tx_errors=" << sendErrors
                          << " ready_age_max_ms=" << maxReadyAgeMs
                          << " pp_valid=" << reportValid << '/' << reportFrames
                          << " uart_sent=" << uartSent << " uart_stale_dropped=" << uartStale
                          << (asyncSudokuEnabled ? " sudoku_async_ms=" : " sudoku_ms=")
                          << (reportSudokuRuns > 0 ? reportSudokuMs / reportSudokuRuns : 0.0)
                          << " sudoku_runs=" << reportSudokuRuns
                          << " lap=" << static_cast<int>(options.lap)
                          << " la=" << static_cast<int>(std::lround(options.lookaheadPx))
                          << '/' << static_cast<int>(std::lround(options.ringLookaheadPx));
                if (handshake) std::cout << " link=" << handshake->phase(linkMs());
                std::cout << std::endl;
                /* SSH 终端断开后 stdout 写失败会置 failbit：清掉标志继续稳定运行，绝不卡死。 */
                if (!std::cout) std::cout.clear();
                if (!std::cerr) std::cerr.clear();
                reportFrames = reportValid = uartSent = uartStale = reportSudokuRuns = 0;
                reportCaptureMs = reportProcessingMs = reportSudokuMs = 0;
                maxFrameGapMs = maxProcessingMs = maxReadyAgeMs = 0;
                maxSendGapMs = maxCameraGapMs = maxDecodeMs = 0;
                sendErrors = 0;
                over20ms = 0;
                overwritten = 0;
                reportStart = reportNow;
            }
            // 阶段 4：可选的交互预览。离线视频可暂停逐帧检查，ESC/q 结束。
            if (args.show) {
                if (!dash.empty()) cv::imshow("Dashboard", dash);
                cv::imshow("Camera", current);
                if (!result.overlay.empty()) cv::imshow("edges", result.overlay);
                if (!result.birdImage.empty()) cv::imshow("bird", result.birdImage);
                if (!result.mask.empty()) cv::imshow("mask", result.mask);
                if (!result.blueMask.empty()) cv::imshow("blue", result.blueMask);
                int delay = args.source == "--image" ? 0 : 1;
                if (args.source == "--video") {
                    const double fps = capture.get(cv::CAP_PROP_FPS);
                    if (std::isfinite(fps) && fps > 0) delay = std::clamp(static_cast<int>(1000.0 / fps - ms), 1, 1000);
                }
                int key = cv::waitKey(delay) & 0xff;
                if (key == ' ' && args.source == "--video") key = cv::waitKey(0) & 0xff;
                if (key == 27 || key == 'q') break;
            }
        }
        // 收尾阶段：显式刷新日志并汇总帧数、有效预瞄帧数和平均处理耗时。
        for (auto* stream : {&csv, &statusCsv, &sudokuCsv}) {
            if (!csvWriteDisabled && stream->is_open()) {
                stream->flush();
                checkCsv(*stream);
            }
        }


        std::cout << "frames=" << frames << " pp_valid_frames=" << valid
                  << " mean_processing_ms=" << (frames ? processTotalMs / frames : 0)
                  << " (not a real-vehicle success rate)\n";
        return frames ? 0 : 1;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }
}
