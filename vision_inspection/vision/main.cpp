#include <opencv2/opencv.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include "img_handle.hpp"
#include "gap_state.hpp"
#include "obstacle_task.hpp"
#include "vision_serial.hpp"
#include "sudoku_reader.hpp"
#include "frame_freshness.hpp"
#include "live_camera.hpp"
#include <cstdlib>
#include <optional>
#include <atomic>
#include <mutex>
#include <thread>

namespace fs = std::filesystem;

// 命令行参数：选择图像/视频/摄像头输入、前端模式、日志目录和显示方式。
struct Arguments {
    std::string source, path, output, configPath, visionUart, sudokuDump;
    TrackMode mode = TrackMode::Hsv;
    cv::Point2f vehiclePoint{config::kVehicleX, config::kVehicleY};
    float lookaheadPx = config::kLookahead; // --lookahead 覆盖；单位鸟瞰像素。
    int obstacleEvery = 1; // --obstacle-every：路障检测帧间隔，>1 时按跳帧省算力。
    bool enableObstacle = false; // 路障检测默认关闭；--obstacle 打开。
    bool tcp = false, show = false, sendHello = false, status = false;
    bool publishCurvature = false; // 显式开启曲率观测，默认关闭。
    bool publishPose = true; // 开启曲率上报时，默认同时发道路横偏 (bit0)、航向 (bit1) 与赛道曲率 (bit5)。
    bool singleEdgePreview = false; // 显式允许普通赛道单边内推，仅作本地预瞄。
    // 单边推算曲率按“实测”发布（不带 bit4）。控制端将不再对它做 200 ms 衰减兜底，
    // 属于安全语义变更，默认关闭，需与 F407 侧一起确认后再开。
    bool singleEdgeTrusted = false;
    // 单边太短时按末端圆弧延长出模拟边线，使快弯里仍能得到预瞄与曲率。
    bool singleEdgeArcExtend = false;
    bool singleEdgeSend = false; // 允许把单边估计按 bit4 上报（控制端按降级曲率处理）。
    bool legacyHello = false; // 仅用于没有 STATUS 反向线的旧部署，人工确认 STOP。
    bool racePreset = false;  // 比赛模式启用曲率与数独，并为实时相机选择高速采集档。
    // 元素段曲率默认**开启**：控制端没有环岛/十字赛段，元素里唯一的方向来源就是
    // 我们发的曲率；不发的话 200 ms 后控制端会衰减到 0 并把车带直冲出赛道。
    // 只想验证普通赛道时用 --no-publish-elements 关掉。
    bool publishElements = true;
    bool crossFill = true; // 十字补线默认开启；--no-cross-fill 可关闭。
    int maxFrames = 0, saveEvery = 1;
    bool cameraMjpg = false;
    int cameraFps = 0; // 0 保留驱动默认帧率。
    bool sudoku = false; // 显式开启数独识别；默认关闭，避免持续占用 CPU。
    int sudokuEvery = 2; // 每 N 帧做一次数独识别。
};

void usage() {
    std::cout << "Usage: ./vision (--image FILE | --video FILE | --camera INDEX) [options]\n"
        "  --camera-mjpg        explicitly request MJPG after opening a live camera\n"
        "  --camera-fps N       override requested fps (0 = leave driver default)\n"
        "  --race               enable curvature and sudoku; live camera requests MJPG at 60 fps\n"
        "  --mode hsv|gray       default hsv; gray uses the assessment pipeline\n"
        "  --config FILE         HSV thresholds (otherwise built-in defaults)\n"
        "  --vehicle-point X Y   vehicle reference in bird-view pixels (default 320 513)\n"
        "  --lookahead PX        preview distance in bird-view pixels (default 120)\n"
        "  --obstacle-every N    run colour obstacle detection every Nth frame (default off)\n"
        "  --obstacle           enable colour obstacle detection (default OFF)\n"
        "  --no-obstacle        keep colour obstacle detection off\n"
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
        "  --no-pose            disable TYPE=1 lateral/heading/v2-track-curvature fields\n"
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
            if (!(px > 10.f && px < 460.f))
                throw std::invalid_argument("--lookahead must be within (10, 460) bird-view pixels");
            a.lookaheadPx = px;
        }
        else if (key == "--obstacle-every") { a.enableObstacle = true; a.obstacleEvery = integer(value(), "--obstacle-every", 1); }
        else if (key == "--obstacle") a.enableObstacle = true;
        else if (key == "--no-obstacle") a.enableObstacle = false;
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
        // 比赛预设：曲率必须开启才能让 F407 进入 READY；数独否则终点会缺块。
        else if (key == "--race") { a.racePreset = true; a.publishCurvature = true; a.sudoku = true; }
        else if (key == "--publish-curvature") a.publishCurvature = true;
        else if (key == "--publish-elements") { a.publishElements = true; a.publishCurvature = true; }
        else if (key == "--no-publish-elements") a.publishElements = false;
        else if (key == "--no-pose") a.publishPose = false;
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
              << " gap=" << (options.gapInputProvided ? task::gapPhaseName(result.gap.phase) : "NOT_CONNECTED")
              << " obstacle=" << (obstacles.hasPrimary ? obstacle::colorName(obstacles.primary.color) : "NONE")
              << " stable=" << (obstacles.hasPrimary && obstacles.primary.stable)
              << " task=" << (options.obstacleTaskInputProvided ? obstacle_task::phaseName(result.obstacleEvent.phase) : "NOT_CONNECTED")
              << " pp_valid=" << result.pursuit.valid
              << " wire_mask=" << wire.validMask;
    if (wire.validMask & vision_link::CurvatureValid)
        std::cout << " wire_curvature_milli=" << wire.curvatureMilli;
    if (wire.validMask & vision_link::LateralValid)
        std::cout << " wire_lat_mm=" << wire.lateralMm;
    if (wire.validMask & vision_link::HeadingValid)
        std::cout << " wire_hdg_mrad=" << wire.headingMrad;
    if (wire.validMask & vision_link::TrackCurvatureValid)
        std::cout << " wire_track_k_milli=" << wire.trackCurvatureMilli;
    std::cout << std::endl;
}

// 运行总流程：准备输入与配置 -> 逐帧调用视觉处理 -> 输出统计/CSV/调试图。
// 本程序只分析图像，不向电机或底盘发送控制命令。
int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--help") { usage(); return 0; }
        const auto args = parse(argc, argv);
        ProcessOptions options;
        options.mode = args.mode;
        options.vehiclePoint = args.vehiclePoint;
        options.lookaheadPx = args.lookaheadPx;
        options.obstacleEvery = args.obstacleEvery;
        options.enableObstacle = args.enableObstacle;
        if (args.status)
            std::cerr << "[vision] obstacle_detection=" << (args.enableObstacle ? "on" : "off")
                      << " every=" << args.obstacleEvery << '\n';
        if (args.status)
            std::cout << "[vision] vehicle_point_px=" << args.vehiclePoint.x << ',' << args.vehiclePoint.y
                      << " lookahead_px=" << args.lookaheadPx << '\n';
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
        if (args.singleEdgeSend)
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
        const int cameraIndex = args.source == "--camera" ? integer(args.path, "--camera", 0) : -1;
        const auto openCamera = [&]() -> bool {
            capture.release();
            if (!capture.open(cameraIndex, cv::CAP_V4L2)) return false;
            // 仅按需请求 MJPG；它不能修复 USB 降速或驱动本身不出帧的问题。
            if (args.cameraMjpg && !capture.set(cv::CAP_PROP_FOURCC,
                cv::VideoWriter::fourcc('M', 'J', 'P', 'G'))) {
                std::cerr << "[camera] device rejected MJPG; check v4l2-ctl --list-formats-ext\n";
            }
            capture.set(cv::CAP_PROP_FRAME_WIDTH, config::kInputWidth);
            capture.set(cv::CAP_PROP_FRAME_HEIGHT, config::kInputHeight);
            // 只按需请求帧率；驱动可能忽略，实际值以启动日志上报为准。
            if (args.cameraFps > 0 && !capture.set(cv::CAP_PROP_FPS, args.cameraFps))
                std::cerr << "[camera] driver rejected " << args.cameraFps << " fps; using negotiated rate\n";
            // 尽量减少驱动排队；驱动可能忽略此请求，需实测确认延迟。
            const bool bufferAccepted = capture.set(cv::CAP_PROP_BUFFERSIZE, 1);
            const auto format = static_cast<unsigned>(capture.get(cv::CAP_PROP_FOURCC));
            const char fourcc[] = {static_cast<char>(format & 0xff),
                static_cast<char>((format >> 8) & 0xff), static_cast<char>((format >> 16) & 0xff),
                static_cast<char>((format >> 24) & 0xff), 0};
            std::cerr << "Camera requested " << (args.cameraMjpg ? "MJPG " : "") << "640x480";
            if (args.cameraFps > 0) std::cerr << " at " << args.cameraFps << " fps";
            std::cerr << ", reported "
                      << capture.get(cv::CAP_PROP_FRAME_WIDTH) << 'x'
                      << capture.get(cv::CAP_PROP_FRAME_HEIGHT) << " fourcc=" << fourcc
                      << ", fps=" << capture.get(cv::CAP_PROP_FPS)
                      << ", buffer_size_1_accepted=" << bufferAccepted << '\n';
            return true;
        };
        if (args.source == "--image") {
            image = cv::imread(args.path, cv::IMREAD_COLOR);
            if (image.empty()) throw std::runtime_error("Cannot read image: " + args.path);
        } else if (args.source == "--video") {
            if (!capture.open(args.path)) throw std::runtime_error("Cannot open video: " + args.path);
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
        bool sudokuPrinted = false;                      // 完整题面与答案只打印一次
        std::ofstream csv;
        std::ofstream sudokuCsv;
        if (!args.output.empty()) {
            if (!fs::create_directory(args.output)) throw std::runtime_error("Output directory already exists");
            csv.open(fs::path(args.output) / "frames.csv");
            if (!csv) throw std::runtime_error("Cannot create frames.csv");
            csv << "frame,source_ms,processing_ms,mode,seed_found,seed_y,blue_support,left_points,right_points,cross,ring,side,preview_found,pp_valid,lateral_m,curvature,steering_deg,gap_phase,gap_fault,gap_distance_m,gap_heading_hold,gap_hold_last_steering,gap_speed_mps,obstacle_count,obstacle_color,obstacle_x,obstacle_y,obstacle_area_px,obstacle_confidence,obstacle_stable,obstacle_event_id,obstacle_phase,obstacle_action,obstacle_event_color,obstacle_event_x,obstacle_event_y,obstacle_event_confidence,obstacle_command_valid,obstacle_fault,wire_valid_mask,wire_curvature_milli,wire_confidence,wire_element\n";
            if (tileReader) {
                sudokuCsv.open(fs::path(args.output) / "sudoku.csv");
                if (!sudokuCsv) throw std::runtime_error("Cannot create sudoku.csv");
                sudokuCsv << "frame,tile,c0,c1,c2,c3,c4,c5,c6,c7,c8,age_ms,sent\n";
            }
        }
        resetVisionState();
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
        std::optional<LiveCamera> liveCamera;
        if (cameraIndex >= 0) {
            liveCamera.emplace([&](cv::Mat& imageOut) {
                if (!capture.isOpened() && !openCamera()) return false;
                if (capture.read(imageOut) && !imageOut.empty()) return true;
                std::cerr << "[camera] frame read failed; retrying\n";
                capture.release();
                return false;
            });
        }
        std::uint64_t lastCameraSequence = 0, reportSkipped = 0;
        double reportWaitMs = 0;
        std::string lastPhaseText;
        double processTotalMs = 0;
        auto reportStart = start;
        int reportFrames = 0, reportValid = 0, uartSent = 0, uartStale = 0;
        double reportCaptureMs = 0, reportProcessingMs = 0, reportSudokuMs = 0;
        // 阶段 3：逐帧处理。记录来源时间和处理耗时；CSV 对每帧留档，
        // 图片按 saveEvery 抽样，减少长视频产生的磁盘占用。
        while (args.maxFrames == 0 || frames < args.maxFrames) {
            // 串口握手节拍放在取帧之前：相机故障时状态机仍要推进，
            // 否则 F407 复位后永远等不到重绑。
            if (visionSender && handshake) {
                const auto now = linkMs();
                try {
                    visionSender->readStatus([&](const vision_link::F407Status& status) {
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
                        visionSender->sendCameraStatus(liveCamera && liveCamera->streaming());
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
            // 低延迟模式：只保留必要的数值处理，跳过调试图和数独识别。
            const bool lowLatency = handshake && handshake->lowLatency();
            const bool saveImages = !args.output.empty() && frames % args.saveEvery == 0;
            options.renderDiagnostics = (args.show || saveImages) && !lowLatency;

            cv::Mat current;
            double sourceMs = 0;
            const auto waitStart = Clock::now();
            auto captureStart = waitStart;
            Clock::time_point frameReceived;
            if (args.source == "--image") {
                if (frames > 0) break;
                current = image;
            } else if (liveCamera) {
                LiveCamera::Frame frame;
                const bool ready = liveCamera->take(frame);
                reportWaitMs += std::chrono::duration<double, std::milli>(Clock::now() - waitStart).count();
                if (!ready) continue;
                current = std::move(frame.image);
                captureStart = frame.started;
                frameReceived = frame.received;
                reportSkipped += frame.sequence - lastCameraSequence - 1;
                lastCameraSequence = frame.sequence;
                sourceMs = std::chrono::duration<double, std::milli>(frameReceived - start).count();
            } else {
                if (!capture.read(current) || current.empty()) break; // end of a decoded video
                sourceMs = capture.get(cv::CAP_PROP_POS_MSEC);
            }
            const auto t0 = Clock::now();
            if (!liveCamera) frameReceived = t0;
            const auto result = img_handle(current, false, options);
            const auto frameReady = Clock::now();
            const double ms = std::chrono::duration<double, std::milli>(frameReady - t0).count();
            processTotalMs += ms;
            valid += result.pursuit.valid;
            if (visionSender && handshake) {
                // 超时就跳过本帧，绝不把实际 >200ms 的旧图伪装成 200ms。
                const auto freshness = vision_link::checkFreshness(
                    std::chrono::duration<double, std::milli>(Clock::now() - captureStart).count());
                // 只有已绑定（或显式 legacy 兜底）才发 TYPE=1；
                // 注意 STATUS 断流时仍保持已绑定会话继续发送，不中断比赛。
                if (freshness.send && vision_link::maySendBusiness(*handshake)) {
                    visionSender->sendTrack(freshness.ageMs, result.wireObservation);
                    ++uartSent;
                } else if (!freshness.send) ++uartStale;
            }
            // 数独每 N 帧识别一次；只有连续两帧完全一致的块才会发送 TYPE=2。
            // LOW_LATENCY 时按约定跳过识别与发送；未绑定时只识别不发送。
            if (tileReader && !lowLatency && frames % args.sudokuEvery == 0) {
                const auto sudokuStart = Clock::now();
                const auto confirmedTiles = tileReader->readAll(current);
                for (const auto& tile : confirmedTiles) {
                    const auto age = std::chrono::duration<double, std::milli>(Clock::now() - captureStart).count();
                    // TYPE=2 与 TYPE=1 用同一判据；离线回放没有发送器时 sent 恒为 false。
                    const bool sendable = visionSender && handshake &&
                        vision_link::maySendBusiness(*handshake) && age <= 200.0;
                    if (sendable) visionSender->sendTile(static_cast<std::uint16_t>(std::ceil(age)),
                                                         tile.index, tile.cells);
                    if (args.status) {
                        std::cout << "[sudoku] tile=" << int(tile.index) << " cells=";
                        for (auto v : tile.cells) std::cout << int(v);
                        std::cout << " age_ms=" << age << " sent=" << sendable << std::endl;
                    }
                    if (sudokuCsv.is_open()) {
                        sudokuCsv << frames << ',' << int(tile.index);
                        for (auto v : tile.cells) sudokuCsv << ',' << int(v);
                        sudokuCsv << ',' << age << ',' << sendable << '\n';
                        if (!sudokuCsv) throw std::runtime_error("Sudoku CSV write failed");
                    }
                }
                if (args.status) {
                    // 先报告本帧看到的 Tag 编号：为空说明标签族不对或太模糊。
                    std::string idText = "tags=";
                    const auto& ids = tileReader->lastIds();
                    if (ids.empty()) idText += "none";
                    else for (std::size_t i = 0; i < ids.size(); ++i)
                        idText += (i ? "," : "") + std::to_string(ids[i]);
                    if (idText != lastTagText) {
                        lastTagText = idText;
                        std::cout << "[sudoku] " << idText
                                  << (ids.empty() ? " (no AprilTag 36h11 detected)" : "");
                        if (!ids.empty()) {
                            // 顺带打印标签边长，太小（例如低于 20 px）往往解不出编号。
                            std::cout << " sizes_px=";
                            const auto& sizes = tileReader->lastSizes();
                            for (std::size_t i = 0; i < sizes.size(); ++i)
                                std::cout << (i ? "," : "") << static_cast<int>(sizes[i]);
                        }
                        std::cout << std::endl;
                        // 某块只看到一张标签时，明确指出缺哪一张。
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
                    // 打印每块的当前识别状态：只在变化时输出，避免每帧刷屏。
                    for (int tile = 0; tile < 4; ++tile) {
                        const auto sig = tileReader->signature(tile);
                        const auto& s = tileReader->state(tile);
                        // 未定位且之前也未定位时不重复打印。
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
                    // 四块都确认后打印完整题面与答案；只算一次，避免重复求解。
                    sudoku::Grid6 board{};
                    if (!sudokuPrinted && tileReader->confirmedBoard(board)) {
                        sudokuPrinted = true;
                        std::cout << "[sudoku] puzzle:" << std::endl;
                        for (int r = 0; r < 6; ++r) {
                            std::cout << "  ";
                            for (int c = 0; c < 6; ++c) {
                                const auto v = board[r * 6 + c];
                                std::cout << (v == 0 ? '.' : static_cast<char>('0' + v)) << ' ';
                            }
                            std::cout << std::endl;
                        }
                        auto answer = board;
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
                reportSudokuMs += std::chrono::duration<double, std::milli>(Clock::now() - sudokuStart).count();
            }
            ++reportFrames;
            reportValid += result.pursuit.valid;
            reportCaptureMs += std::chrono::duration<double, std::milli>(frameReceived - captureStart).count();
            reportProcessingMs += ms;
            remote.imshow("Camera", current);
            // 阶段 4：记录结构化逐帧指标并按指定间隔保存输入和中间结果，
            // 这样既能定位某帧误检，也能控制长录像占用空间。
            if (csv.is_open()) {
                csv << frames << ',' << sourceMs << ',' << ms << ','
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
                csv << ',' << wire.validMask << ',' << wire.curvatureMilli << ',' << wire.confidence
                    << ',' << static_cast<int>(wire.element) << '\n';
                if (!csv) throw std::runtime_error("CSV write failed");
                if (saveImages) {
                    const std::string prefix = cv::format("%06d_", frames);
                    auto save = [&](const char* suffix, const cv::Mat& picture) {
                        if (!picture.empty() && !cv::imwrite((fs::path(args.output) / (prefix + suffix + ".png")).string(), picture))
                            throw std::runtime_error("Image write failed");
                    };
                    save("input", current); save("mask", result.mask); save("blue", result.blueMask);
                    save("edges", result.overlay); save("bird", result.birdImage); save("obstacles", result.obstacles.overlay);
                }
            }
            ++frames;
            // 每秒报告实际循环帧率、采集等待和算法耗时，便于 Zero 3 上定位瓶颈。
            const auto reportNow = Clock::now();
            const double reportSeconds = std::chrono::duration<double>(reportNow - reportStart).count();
            const bool periodicReport = reportSeconds >= 1.0;
            if (args.status && (frames == 1 || periodicReport))
                printVisionStatus(frames - 1, result, options);
            if (periodicReport) {
                std::cout << "fps=" << reportFrames / reportSeconds
                          << " capture_ms=" << reportCaptureMs / reportFrames
                          << " processing_ms=" << reportProcessingMs / reportFrames
                          << " pp_valid=" << reportValid << '/' << reportFrames
                          << " uart_sent=" << uartSent << " uart_stale_dropped=" << uartStale
                          << " sudoku_ms=" << reportSudokuMs;
                if (liveCamera) std::cout << " frame_wait_ms=" << reportWaitMs / reportFrames
                                          << " camera_skipped=" << reportSkipped;
                if (handshake) std::cout << " link=" << handshake->phase(linkMs());
                std::cout << std::endl;
                reportFrames = reportValid = uartSent = uartStale = 0;
                reportCaptureMs = reportProcessingMs = reportSudokuMs = 0;
                reportWaitMs = 0;
                reportSkipped = 0;
                reportStart = reportNow;
            }
            // 阶段 4：可选的交互预览。离线视频可暂停逐帧检查，ESC/q 结束。
            if (args.show) {
                cv::imshow("Camera", current); cv::imshow("edges", result.overlay); cv::imshow("bird", result.birdImage);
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
        if (csv.is_open()) { csv.flush(); if (!csv) throw std::runtime_error("CSV flush failed"); }
        if (sudokuCsv.is_open()) { sudokuCsv.flush(); if (!sudokuCsv) throw std::runtime_error("Sudoku CSV flush failed"); }
        std::cout << "frames=" << frames << " pp_valid_frames=" << valid
                  << " mean_processing_ms=" << (frames ? processTotalMs / frames : 0)
                  << " (not a real-vehicle success rate)\n";
        return frames ? 0 : 1;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }
}
