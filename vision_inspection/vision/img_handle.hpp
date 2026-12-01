#pragma once
#include <opencv2/opencv.hpp>
#include "track_frontend.hpp"
#include "img_show.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>
#include "TcpImshowServer.hpp"
#include "bird_view.hpp"
#include "cross_state.hpp"
#include "center_select.hpp"
#include "track_config.hpp"
#include "debug_draw.hpp"
#include "pure_pursuit.hpp"
#include "ring_state.hpp"
#include "gap_state.hpp"
#include "obstacle_detector.hpp"
#include "obstacle_task.hpp"
#include "vision_link.hpp"
#include "curvature_observation.hpp"
#include "global.hpp"
// 方向：0=上，1=右，2=下，3=左
static const int kDir[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};

// 取当前点附近 blockSize × blockSize 的平均亮度，作为局部判定依据。
// 局部阈值 = 平均亮度 - clipValue。
// 像素亮度低于局部阈值时视为墙；效果仍需结合光照验证。
// 迷宫巡线：side=+1 贴左墙，side=-1 贴右墙。
inline std::vector<cv::Point> mazeWalk(const cv::Mat& img, int startX, int startY, int side,
                                     bool binaryInput = false)
{   
    const int blockSize  = config::kMazeBlockSize;    // 局部阈值窗口，必须为大于 1 的奇数
    const int clipValue  = config::kMazeClipValue;   // 阈值偏移；越大越不容易判为墙
    const int startDir   = config::kMazeStartDirection;    // 初始方向，0 表示向上
    const int stallLimit = config::kMazeStallLimit;   // 连续若干步未向画面上方推进时退出

    std::vector<cv::Point> pts;
    if (img.empty() || img.type() != CV_8UC1) return pts;
    if (blockSize <= 1 || blockSize % 2 == 0) return pts;
    if (side != 1 && side != -1) return pts;

    const int maxPts = img.rows * 2;
    const int half   = blockSize / 2;
    const int W = img.cols, H = img.rows;

    // 左手：斜前方 = 正前 + 左(d+3)，撞墙右转(d+1)
    // 右手：斜前方 = 正前 + 右(d+1)，撞墙左转(d+3)
    const int diagTurn  = (side > 0) ? 3 : 1;
    const int blockTurn = (side > 0) ? 1 : 3;

    pts.reserve(maxPts);

    int x = startX, y = startY, dir = startDir, turn = 0;
    int bestY = y, sinceProgress = 0;

    while((int)pts.size() < maxPts && turn < 4 &&
           x > half && x < W - half - 1 &&
           y > half && y < H - half - 1)
    {
        if (sinceProgress > stallLimit) break;

        // Binary masks use an explicit threshold: a black neighborhood must
        // never become traversable just because its local average is zero.
        int localThres = 128;
        if (!binaryInput) {
            int sum = 0;
            for (int dy = -half; dy <= half; ++dy)
                for (int dx = -half; dx <= half; ++dx)
                    sum += img.at<uchar>(y + dy, x + dx);
            localThres = sum / (blockSize * blockSize) - clipValue;
        }

        const int fx = kDir[dir][0], fy = kDir[dir][1];
        const int diagDir = (dir + diagTurn) % 4;
        const int dx2 = kDir[dir][0] + kDir[diagDir][0];
        const int dy2 = kDir[dir][1] + kDir[diagDir][1];

        const int front = img.at<uchar>(y + fy, x + fx);
        const int diag  = img.at<uchar>(y + dy2, x + dx2);

        if (front < localThres) {
            // 正前方是墙：原地转向，不移动。
            dir = (dir + blockTurn) % 4;
            ++turn;
        } else if (diag < localThres) {
            // 正前方通、斜前方是墙：直走，贴着墙。
            x += fx;  y += fy;
            pts.emplace_back(x, y);
            turn = 0;
        } else {
            // 斜前方也通：斜走一步，并调整方向。
            x += dx2; y += dy2;
            dir = (dir + diagTurn) % 4;
            pts.emplace_back(x, y);
            turn = 0;
        }

        // 停滞保护：防止在丢线处反复摆动耗尽搜索步数。
        if (y < bestY) { bestY = y; sinceProgress = 0; }
        else           { ++sinceProgress; }
    }
    return pts;
}


// 寻找起始行。
// 从底部向上寻找第一个满足以下条件的候选行：
// 1. 有一段足够宽的连续亮区；
// 2. 亮区两端都在画面内，并保留 margin 边缘余量；
// 3. 两端外侧平均亮度小于赛道平均亮度的 wallRatio 倍。

inline bool findMazeStartRow(const cv::Mat& gray, int& seedY, int& leftX, int& rightX)
{
    const int margin      = 5;   // 边缘安全余量；调整巡线窗口时需同步检查
    const int minRunRatio = 6;   // 亮区宽度至少为图像宽度的 1/6
    const int probe       = 4;   // 亮区外侧探测像素数
    const double wallRatio = 0.55;   // 外侧像素与赛道平均亮度的比例上限

    if (gray.empty() || gray.type() != CV_8UC1) return false;

    const int W = gray.cols, H = gray.rows;
    const int minRun = W / minRunRatio;

    // 起始行保留底边余量，避免被巡线函数的边界条件拒绝。
    cv::Mat thresholdScratch; // 仅复用一行阈值输出，不生成整幅二值图。
    for (int y = H - margin; y >= H / 6; --y) {
        const int brightThres = static_cast<int>(cv::threshold(gray.row(y), thresholdScratch,
            0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU));
        const uchar* row = gray.ptr<uchar>(y);
        int bestLen = 0, bestL = -1, bestR = -1, runStart = -1;

        for (int x = 0; x < W; ++x) {
            const bool bright = row[x] > brightThres;
            if (bright && runStart < 0) runStart = x;
            if ((!bright || x == W - 1) && runStart >= 0) {
                const int end = bright ? x : x - 1;
                const int len = end - runStart + 1;
                if (len > bestLen) 
                { bestLen = len; bestL = runStart; bestR = end; }
                runStart = -1;
            }
        }

        if (bestLen < minRun) continue;
        if (bestL < margin || bestR > W - 1 - margin) continue;

        // 估计候选亮区的平均亮度。
        double trackSum = 0;
        int trackCnt = 0;
        for (int x = bestL; x <= bestR; x += 7) { trackSum += row[x]; ++trackCnt; }
        if (trackCnt == 0) continue;
        const double trackMean = trackSum / trackCnt;

        // 检查两端外侧是否足够暗，过滤亮度渐变等造成的假边界。
        double lSum = 0, rSum = 0;
        for (int k = 1; k <= probe; ++k) {
            lSum += row[bestL - k];
            rSum += row[bestR + k];
        }
        const double wallMax = trackMean * wallRatio;
        if (lSum / probe < wallMax && rSum / probe < wallMax) {
            seedY = y; leftX = bestL; rightX = bestR;
            return true;
        }
    }
    return false;
}

static bird::CrossStateMachine crossMachine;
static bird::CenterLineSelector centerSelector;
static bird::RingStateMachine ringMachine;
// 处理连续帧时复用状态机，保留断路阶段和路障轨迹；resetVisionState 会清空它们。
static task::GapStateMachine gapMachine;
static obstacle::Stabilizer obstacleStabilizer;
static obstacle_task::Machine obstacleTaskMachine;
// 图像处理入口可选择原灰度算法或新增 HSV 前端，便于同一数据集对比。
enum class TrackMode { Gray, Hsv };
struct ProcessOptions {
    bool renderDiagnostics = true; // 兼容旧调用；主程序根据显示、存图和 TCP 订阅按需关闭绘图。
    TrackMode mode = TrackMode::Gray; // retain the old behavior for old callers
    track::FrontendConfig frontend;
    cv::Point2f vehiclePoint{config::kVehicleX, config::kVehicleY}; // 鸟瞰坐标系中的车辆参考点。
    bool singleEdgePreview = false; // HSV 双边检测失败时，允许用可信单边生成调试预瞄。
    bool crossFill = true; // 十字路口按拐点前走向延长左右边线再推算中线。
    bool enableRing = true; // 允许环岛状态机识别与进出环选线。
    bool enableCross = true; // 允许十字状态机识别与十字补线。
    bool adaptiveLookahead = true; // 急弯自动收缩预瞄弦长、直道随速小幅前伸。
    float vehicleSpeedMps = 0.f; // 由 F407 STATUS v2 反馈的实测车速（m/s），未知时为 0。
    vision_link::CurvatureOptions curvature; // 默认关闭；确认几何标定后才允许曲率进入通信观测。
    task::GapInput gapInput; // 由路线/编码器/IMU/控制接口提供的断路输入。
    bool gapInputProvided = false; // 测试或实际集成层已提供本帧断路数据时设为 true。
    int lap = 0; // 当前圈数；由控制/路线层提供，未知时保持 0 并暂停路障策略。
    std::uint32_t obstacleAckEventId = 0; // 控制层正在确认的路障事件编号。
    obstacle_task::Ack obstacleAck = obstacle_task::Ack::None; // 控制层对事件的接收/完成/拒绝反馈。
    bool obstacleTaskInputProvided = false; // 收到有效圈数和确认数据后设为 true。
};
// 每帧结果包：保存巡线/场景/预瞄输出和可视化中间图，供回放日志使用。
struct FrameResult {
    bool seedFound = false;
    bool singleEdge = false; // 单边估计只供本地预瞄和调试，不代表双边路况已确认。
    bool crossFilled = false; // 本帧是否对十字做了边线延长补线。
    bool previewFound = false;
    int seedY = -1;
    double blueSupport = 0; // only defined for HSV mode; not confidence/probability
    std::size_t leftPoints = 0, rightPoints = 0;
    bird::CrossState cross = bird::CrossState::None;
    bird::RingState ring = bird::RingState::None;
    std::string selectedSide = "NONE";
    control::PurePursuitResult pursuit;
    bird::RoadPoseError roadPose;
    float trackCurvatureInvM = 0.f;
    bool trackCurvatureValid = false;
    task::GapOutput gap;
    obstacle::Observation obstacles; // 当前帧三色障碍候选、主目标和可视化图。
    obstacle_task::Event obstacleEvent; // 路障策略输出给控制组的单个待处理事件。
    vision_link::TrackObservation wireObservation; // 映射到 F407 TYPE=1 协议的本帧道路/元素观测。
    cv::Mat mask, blueMask, overlay, birdImage; // 循线前端和鸟瞰处理的调试图像。
};
// 新视频或丢帧后重置时序状态，避免上一次运行中的环岛/十字状态泄漏。
inline void resetVisionState() {
    crossMachine = bird::CrossStateMachine{};
    centerSelector = bird::CenterLineSelector{};
    ringMachine = bird::RingStateMachine{};
    gapMachine.reset();
    obstacleStabilizer.reset();
    obstacleTaskMachine.reset();
}
// 单帧主处理链：图像检查与预处理 -> 选择前端并跟踪左右边线 -> 鸟瞰映射/
// 平滑/重采样 -> 识别十字和环岛并选中线 -> 预瞄及 Pure Pursuit -> 调试输出。
inline FrameResult img_handle(const cv::Mat& img, bool saveBirdImage = false,
                              const ProcessOptions& options = ProcessOptions{}){
    FrameResult result;
    const bool renderMaze = options.renderDiagnostics || remote.wants("maze");
    const bool renderBird = options.renderDiagnostics || saveBirdImage || remote.wants("bird");
    const bool renderObstacles = options.renderDiagnostics || remote.wants("obstacles");

    leftLine.clear();
    rightLine.clear();

    if (img.empty()) {
        resetVisionState();
        return result;
    }

    if (img.cols != bird::kInputWidth ||
        img.rows != bird::kInputHeight) {
        CV_Error(cv::Error::StsBadSize,"Calibration tables require a 640x480 input image");
    }
    // 灰度化。
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    // 高斯滤波。
    cv::GaussianBlur(gray, blurred, cv::Size(5, 5), 1.4);
    // 起点使用逐行 OTSU，巡线使用局部阈值。
    // 以下固定阈值调用仅保留作对照，不参与运行。
    //cv::threshold(gray, binary, 200, 255, cv::THRESH_BINARY);

    // 起点搜索只计算当前候选行的阈值，不执行全图二值化。


    // 寻找左右边线。
    int seedY = -1, leftX = -1, rightX = -1;
    std::vector<cv::Point> debugLeft, debugRight; // 仅供绘图：不进入状态机或串口观测。
    cv::Mat sharedHsv; // HSV 模式下一帧只转换一次，赛道与路障模块共用。
    // 阶段 1：按当前模式生成起点并追踪左右边界。HSV 模式使用显式二值掩膜；
    // Gray 模式保留考核算法，方便对同一帧做公平对照。
    if (options.mode == TrackMode::Hsv) {
        auto observation = track::segment(img, options.frontend);
        if (options.singleEdgePreview && !observation.seedFound) {
            track::findClippedSeed(observation, options.frontend);
            result.singleEdge = observation.seedFound;
        }
        sharedHsv = observation.hsv;
        result.mask = observation.roadMask;
        result.blueMask = observation.blueMask;
        result.blueSupport = observation.blueSupport;
        if (observation.seedFound) {
            seedY = observation.seedY; leftX = observation.leftX; rightX = observation.rightX;
            if (leftX >= 0) leftLine = mazeWalk(result.mask, leftX + 1, seedY, +1, true);
            if (rightX >= 0) rightLine = mazeWalk(result.mask, rightX - 1, seedY, -1, true);
        } else if (renderBird || renderMaze) {
            // 未开控制用单边回退时，也尝试找到可信的贴边种子，仅用于图传。
            track::findClippedSeed(observation, options.frontend);
            if (observation.seedFound && observation.leftX >= 0)
                debugLeft = mazeWalk(result.mask, observation.leftX + 1, observation.seedY, +1, true);
            if (observation.seedFound && observation.rightX >= 0)
                debugRight = mazeWalk(result.mask, observation.rightX - 1, observation.seedY, -1, true);
        }
    } else if (findMazeStartRow(blurred, seedY, leftX, rightX)) {
        leftLine  = mazeWalk(blurred, leftX + 1, seedY, +1);
        rightLine = mazeWalk(blurred, rightX - 1, seedY, -1);
    }
    result.seedFound = seedY >= 0;
    result.seedY = seedY;
    // 路障单独处理，不混入白色赛道掩膜：先按颜色和形状找候选，再跨帧关联。
    // 输出坐标仍是图像像素；此处不根据颜色触发绕行或停车动作。
    result.obstacles = obstacleStabilizer.update(obstacle::detect(img, {}, sharedHsv, renderObstacles));
    // 将稳定主目标映射为控制仓库定义的 TYPE=1 元素码；未标定字段保持无效。
    if (result.obstacles.hasPrimary && result.obstacles.primary.stable) {
        const auto& target = result.obstacles.primary;
        const auto color = target.color == obstacle::Color::Green ? vision_link::Element::GreenObstacle :
            target.color == obstacle::Color::Yellow ? vision_link::Element::YellowObstacle :
            target.color == obstacle::Color::Red ? vision_link::Element::RedObstacle : vision_link::Element::None;
        result.wireObservation.element = color;
        result.wireObservation.confidence = vision_link::confidencePermille(target.confidence);
        result.wireObservation.tagId = 255;
        result.wireObservation.distanceMm = 0;
        result.wireObservation.validMask = 0;
    }
    if (options.obstacleTaskInputProvided && options.lap >= 1) {
        obstacle_task::Input taskInput;
        taskInput.lap = options.lap;
        taskInput.ackEventId = options.obstacleAckEventId;
        taskInput.ack = options.obstacleAck;
        for (const auto& candidate : result.obstacles.candidates) {
            if (candidate.stable) taskInput.targets.push_back(candidate);
        }
        result.obstacleEvent = obstacleTaskMachine.update(taskInput);
    } else {
        result.obstacleEvent = obstacleTaskMachine.current();
    }
    // 断路阶段机需要路线定位、编码器与 IMU 数据；图像模块本身不臆测断路入口。
    if (options.gapInputProvided) {
        auto gapInput = options.gapInput;
        gapInput.trackVisible = result.seedFound && !result.singleEdge;
        result.gap = gapMachine.update(gapInput);
    } else {
        result.gap = gapMachine.current();
    }

    // 仅在有调试窗口订阅、显式保存时生成原图边线叠加图，避免无订阅时复制和绘制整帧。
    cv::Mat vis;
    if (renderMaze) {
        cv::cvtColor(blurred, vis, cv::COLOR_GRAY2BGR);
        if (seedY >= 0) {
            cv::line(vis, cv::Point(0, seedY), cv::Point(vis.cols - 1, seedY), cv::Scalar(0, 255, 255), 1);
            cv::circle(vis, cv::Point(leftX + 1, seedY), 5, cv::Scalar(0, 255, 0), 2);
            cv::circle(vis, cv::Point(rightX - 1, seedY), 5, cv::Scalar(0, 255, 255), 2);
        }
        imgviz::drawPoints(vis, leftLine, cv::Scalar(0, 0, 255), 2);
        imgviz::drawPoints(vis, rightLine, cv::Scalar(255, 0, 0), 2);
    }
    // 阶段 2：用标定表把原图边线映射到鸟瞰坐标，再平滑并按等距采样；
    // 后续几何检测在此坐标系中进行。物理尺度仍取决于现场标定。
    // 原图边线通过去畸变和逆透视组合表转换到鸟瞰坐标。
    std::vector<cv::Point2f> ipmL;
    std::vector<cv::Point2f> ipmR;

    bird::transformPoints(leftLine,  ipmL);
    bird::transformPoints(rightLine, ipmR);
    const auto filteredL = bird::suppressLateralSpikes(ipmL, config::kLateralMedianRadius,
                                                        config::kLateralMedianMaxDeviationPx);
    const auto filteredR = bird::suppressLateralSpikes(ipmR, config::kLateralMedianRadius,
                                                        config::kLateralMedianMaxDeviationPx);
    const auto smoothL = bird::smoothPoints(filteredL, config::kSmoothRadius);
    const auto smoothR = bird::smoothPoints(filteredR, config::kSmoothRadius);

    // 以鸟瞰像素为单位做等距重采样；物理距离需另行标定。
    const float sampleSpacing = config::kSampleSpacing;

    const auto sampleL = bird::resamplePoints(smoothL, sampleSpacing);

    const auto sampleR = bird::resamplePoints(smoothR, sampleSpacing);
    cv::Mat birdView;
    if (renderBird) {
        birdView = cv::Mat(bird::kHeight, bird::kWidth, CV_8UC3, cv::Scalar(0, 0, 0));
        bird::drawPoints(birdView, smoothL, cv::Scalar(100, 100, 100));
        bird::drawPoints(birdView, smoothR, cv::Scalar(100, 100, 100));
        bird::drawPoints(birdView, sampleL, cv::Scalar(0, 0, 255));
        bird::drawPoints(birdView, sampleR, cv::Scalar(255, 0, 0));
    }
    const float roadHalfWidth = config::kRoadHalfWidth;
    // 车辆参考点：状态机、补线和预瞄都用同一个点。
    const cv::Point2f& vehiclePoint = options.vehiclePoint;
    cv::Point2f leftCorner(0.f, 0.f);
    cv::Point2f rightCorner(0.f, 0.f);

    // 阶段 3：检测十字/环岛并推进对应状态机；特殊场景下据状态选择
    // 可用的单侧推算中线，普通赛道则沿常规中线继续。
    const bool crossFound = options.enableCross && bird::detectCross(
        sampleL, sampleR, leftCorner, rightCorner);

    cv::Point2f ringLeftCorner(0.f, 0.f);
    cv::Point2f ringRightCorner(0.f, 0.f);
    float ringLeftAngle = 0.f;
    float ringRightAngle = 0.f;

    bool ringLeftCornerFound =
        bird::findCorner(sampleL, ringLeftCorner, ringLeftAngle);

    bool ringRightCornerFound =
        bird::findCorner(sampleR, ringRightCorner, ringRightAngle);
    bird::RingState ringState = options.enableRing ? ringMachine.state : bird::RingState::None;

    // 直道远端接缝可在一侧边线上留下折角。近端双边确认直道后，
    // 只让两个预瞄距离以内的单侧角点参与入口、入口恢复及单侧十字补线。
    const bool beforeRingTurn = ringState == bird::RingState::None ||
        ringState == bird::RingState::LeftBegin || ringState == bird::RingState::RightBegin ||
        ringState == bird::RingState::LeftIn || ringState == bird::RingState::RightIn;
    if (beforeRingTurn && crossMachine.state == bird::CrossState::None &&
        ringLeftCornerFound != ringRightCornerFound && bird::straightApproach(sampleL, sampleR)) {
        if (ringLeftCornerFound)
            ringLeftCornerFound = bird::findCorner(sampleL, ringLeftCorner, ringLeftAngle, 4, 55.f, 135.f, bird::kApproachSamples);
        else
            ringRightCornerFound = bird::findCorner(sampleR, ringRightCorner, ringRightAngle, 4, 55.f, 135.f, bird::kApproachSamples);
    }
    const bool checkRingEntry = options.enableRing && !crossFound && ringState == bird::RingState::None &&
        (!options.enableCross || crossMachine.state == bird::CrossState::None);
    cv::Point2f entryCorner;
    const bool leftRingBegin = checkRingEntry && ringLeftCornerFound &&
        bird::detectLeftRingBegin(sampleL, sampleR, entryCorner);
    const bool rightRingBegin = checkRingEntry && ringRightCornerFound &&
        bird::detectRightRingBegin(sampleL, sampleR, entryCorner);
    if (options.enableRing) {
        const bool ringActive = ringState != bird::RingState::None;
        if (ringActive || (!crossFound && (!options.enableCross || crossMachine.state == bird::CrossState::None))) {
            ringState = ringMachine.update(ringActive ? false : leftRingBegin,
                ringActive ? false : rightRingBegin, ringLeftCornerFound,
                ringRightCornerFound, sampleL, sampleR);
        } else {
            ringMachine.entryFrames = ringMachine.entrySide = 0;
        }
    } else {
        ringMachine = bird::RingStateMachine{};
        ringState = bird::RingState::None;
    }
    const bool ringActive = ringState != bird::RingState::None;
    // 车辆参考点：供状态机和预瞄计算使用。
    cv::Point2f previewPoint;

    // 更新十字状态；已激活的环岛屏蔽新的十字检测。
    const bird::CrossState state = options.enableCross
        ? crossMachine.update(!ringActive && crossFound, leftCorner, rightCorner,
                              vehiclePoint, sampleL.size(), sampleR.size())
        : (crossMachine = bird::CrossStateMachine{}, bird::CrossState::None);

    // 几何补线：已确认十字时直接延长；仅单侧角点时要求外张且对侧为真长直道，防止把普通弯道拉直。
    auto opensOutward = [](const std::vector<cv::Point2f>& edge, const cv::Point2f& corner, bool isLeft) {
        const auto at = std::find(edge.begin(), edge.end(), corner);
        if (at == edge.end()) return false;
        const std::size_t idx = static_cast<std::size_t>(std::distance(edge.begin(), at));
        if (idx + 4 >= edge.size()) return false;
        return isLeft ? (edge[idx + 4].x < corner.x - 8.f) : (edge[idx + 4].x > corner.x + 8.f);
    };
    std::vector<cv::Point2f> fillL, fillR;
    bird::CrossFillSides filled;
    if (options.crossFill && options.enableCross && !ringActive && ringState == bird::RingState::None &&
        !leftRingBegin && !rightRingBegin) {
        bool allowL = false, allowR = false;
        if (crossFound || state != bird::CrossState::None) {
            allowL = ringLeftCornerFound;
            allowR = ringRightCornerFound;
        } else if (ringLeftCornerFound != ringRightCornerFound) {
            allowL = ringLeftCornerFound && bird::isLongStraight(sampleR) && opensOutward(sampleL, ringLeftCorner, true);
            allowR = ringRightCornerFound && bird::isLongStraight(sampleL) && opensOutward(sampleR, ringRightCorner, false);
        }
        if (allowL || allowR) {
            const float targetY = vehiclePoint.y - (config::kLookahead + 60.f);
            filled = bird::fillCrossCorners(sampleL, sampleR, allowL, ringLeftCorner,
                                           allowR, ringRightCorner, targetY, fillL, fillR);
        }
    }
    const bool crossFilled = filled.left || filled.right;
    const auto centerL = bird::offsetToCenter(filled.left ? fillL : sampleL, roadHalfWidth, +1);
    const auto centerR = bird::offsetToCenter(filled.right ? fillR : sampleR, roadHalfWidth, -1);
    // 只把实际补过的边画成橙色，方便检查是哪侧在补线。
    if (renderBird && filled.left) bird::drawPoints(birdView, fillL, cv::Scalar(0, 165, 255));
    if (renderBird && filled.right) bird::drawPoints(birdView, fillR, cv::Scalar(0, 165, 255));

    const auto singleFillCenter = bird::selectSingleCrossFill(filled.left, filled.right, centerL, centerR);
    bird::CenterLineSelection selected;
    if (result.singleEdge) {
        // 单边种子在非断路/无主路障时保持可用；环岛阶段优先沿环岛选线回退。
        const bool visibleLeft = leftX >= 0;
        const auto& center = visibleLeft ? centerL : centerR;
        const auto& edge = visibleLeft ? sampleL : sampleR;
        if (result.gap.phase == task::GapPhase::Disabled && !result.obstacles.hasPrimary) {
            if (ringState != bird::RingState::None) {
                selected = bird::selectRingCenter(ringState, centerL, centerR);
            }
            if (!selected.line && edge.size() >= 12 &&
                edge.front().y - edge.back().y >= 40.f && center.size() >= 2) {
                // 复用已经按半个标定路宽向内偏移的候选中线。
                selected = {&center, visibleLeft ? "SINGLE_LEFT" : "SINGLE_RIGHT"};
            }
        }
    } else if (singleFillCenter.line) {
        // 只有一侧补线成功时优先用它，不让普通选线的左侧优先盖掉右侧补线。
        selected = singleFillCenter;
    } else if (state != bird::CrossState::None) {
        selected = centerSelector.update(state, centerL, centerR,
            vehiclePoint, sampleL.size(), sampleR.size());
    } else if (ringState != bird::RingState::None) {
        selected = bird::selectRingCenter(ringState, centerL, centerR);
    } else {
        selected = centerSelector.update(state, centerL, centerR,
            vehiclePoint, sampleL.size(), sampleR.size());
    }
    const std::vector<cv::Point2f>* selectedCenter = selected.line;

    // 仅用于图传：控制路径没有选出中线时（未开单边回退，或单边线没过门槛），
    // 仍然把可信的单边、内推中线和预瞄点画出来，方便现场判断。
    // 这条调试线不参与曲率、状态机或串口观测。
    std::vector<cv::Point2f> debugSample, debugCenter;
    cv::Point2f debugPreview(0.f, 0.f);
    bool hasDebugPreview = false;
    if (selectedCenter == nullptr && (renderBird || renderMaze) &&
        (!debugLeft.empty() || !debugRight.empty())) {
        const bool debugVisibleLeft = !debugLeft.empty();
        std::vector<cv::Point2f> ipmDebug;
        bird::transformPoints(debugVisibleLeft ? debugLeft : debugRight, ipmDebug);
        const auto debugFiltered = bird::suppressLateralSpikes(
            ipmDebug, config::kLateralMedianRadius, config::kLateralMedianMaxDeviationPx);
        debugSample = bird::resamplePoints(
            bird::smoothPoints(debugFiltered, config::kSmoothRadius), sampleSpacing);
        if (debugSample.size() >= 2) {
            debugCenter = bird::offsetToCenter(debugSample, roadHalfWidth,
                                               debugVisibleLeft ? +1 : -1);
            if (debugCenter.size() >= 2)
                hasDebugPreview = bird::findPreviewPoint(
                    debugCenter, vehiclePoint, debugPreview, config::kLookahead);
        }
    }


//    std::cout << "state=" << static_cast<int>(state)<< " selectedSide=" << selected.side
//           << " leftCount=" << sampleL.size()<< " rightCount=" << sampleR.size()<< std::endl;

    // 阶段 4：沿选中的中线寻找预瞄点，换算预瞄角、Pure Pursuit 曲率以及道路系误差/赛道本体曲率。
    // 这里只计算候选控制量，不下发到底盘；点不足或丢线时结果保持无效。
    bool hasPreview = false;
    float signedTrackKappaPx = 0.f;
    bool trackKappaOk = false;

    if (selectedCenter != nullptr) {
        if (options.adaptiveLookahead) {
            hasPreview = bird::findAdaptivePreviewPoint(
                *selectedCenter, vehiclePoint, previewPoint,
                config::kLookahead, config::kLookaheadMin,
                config::kLookaheadCurvatureGainPx, options.vehicleSpeedMps,
                config::kLookaheadSpeedGainPxPerMps, &signedTrackKappaPx, &trackKappaOk);
        } else {
            hasPreview = bird::findPreviewPoint(
                *selectedCenter, vehiclePoint, previewPoint, config::kLookahead);
            signedTrackKappaPx = bird::estimateSignedPathCurvaturePx(
                *selectedCenter, 0, config::kTrackCurvatureStride,
                config::kTrackCurvatureMaxSamples, &trackKappaOk);
        }
        result.roadPose = bird::calculateRoadPoseError(
            *selectedCenter, vehiclePoint, config::kMetersPerPixel);
        if (trackKappaOk && config::kMetersPerPixel > 0.f) {
            const float invM = signedTrackKappaPx / config::kMetersPerPixel;
            if (std::isfinite(invM)) {
                result.trackCurvatureInvM = invM;
                result.trackCurvatureValid = true;
            }
        }
    }
    float previewAngle = 0.f;

    if (hasPreview) {previewAngle = bird::calculatePreviewAngle(
            vehiclePoint, previewPoint);
    }
    control::PurePursuitResult pp;

if (hasPreview) {
    pp = control::calculatePurePursuit(vehiclePoint, previewPoint,
        config::kMetersPerPixel, config::kWheelBaseMeters,
        config::kPurePursuitMaxCurvature);
}
    // 阶段 5：把左右推算中线、选用中线、预瞄点和状态画在鸟瞰图上，
    // 并把当前帧结果封装返回给离线日志或上层调用者。
    if (renderBird) {
    // 单边调试线用青色边线 + 品红中线，和正式选中的白色中线区分开。
    bird::drawPoints(birdView, debugSample, cv::Scalar(0, 255, 255));
    bird::drawPoints(birdView, debugCenter, cv::Scalar(255, 0, 255));
    if (hasDebugPreview)
        cv::circle(birdView, cv::Point(cvRound(debugPreview.x), cvRound(debugPreview.y)),
                   6, cv::Scalar(0, 255, 255), cv::FILLED);
    debug_draw::drawCenterLines(birdView,centerL,centerR);
    if (selectedCenter != nullptr) {
        bird::drawPoints(birdView, *selectedCenter,cv::Scalar(255, 255, 255));
    }
    debug_draw::drawPreview(birdView,hasPreview,vehiclePoint,previewPoint,previewAngle);

    debug_draw::drawCross(birdView,crossFound,
    leftCorner,rightCorner);

    debug_draw::drawState(birdView,state);
    debug_draw::drawRingState(birdView, ringState);
    const bool ppCalibrated = config::kMetersPerPixel > 0.f && config::kWheelBaseMeters > 0.f;
    debug_draw::drawPurePursuit(birdView, pp, hasPreview, ppCalibrated);
    }
    result.previewFound = hasPreview;
    result.leftPoints = sampleL.size(); result.rightPoints = sampleR.size();
    result.cross = state; result.ring = ringState;
    result.crossFilled = crossFilled;
    result.selectedSide = selected.side;
    result.pursuit = pp;
    // 普通赛道与允许上报的环岛/十字路线都输出曲率观测；断路盲走活动期间不覆盖。
    const bool ordinaryTrack = state == bird::CrossState::None && !crossFound && !crossFilled &&
        ringState == bird::RingState::None && !leftRingBegin && !rightRingBegin &&
        result.gap.phase == task::GapPhase::Disabled;
    const bool elementRoute = state != bird::CrossState::None || crossFound || crossFilled ||
        ringState != bird::RingState::None || leftRingBegin || rightRingBegin;
    const bool publishRoute = result.gap.phase == task::GapPhase::Disabled &&
        (ordinaryTrack || (options.curvature.publishElements && elementRoute));
    const bool published = vision_link::mapCurvature(
        pp, result.seedFound, hasPreview, publishRoute,
        options.curvature, result.wireObservation, result.singleEdge);
    vision_link::mapRoadPose(
        result.roadPose.valid, result.roadPose.lateralMeters, result.roadPose.headingRad,
        result.trackCurvatureInvM, result.trackCurvatureValid,
        published, result.singleEdge, options.curvature, result.wireObservation);
    if (published && result.wireObservation.element == vision_link::Element::None) {
        if (ringState != bird::RingState::None)
            result.wireObservation.element = vision_link::Element::Ring;
        else if (state != bird::CrossState::None)
            result.wireObservation.element = vision_link::Element::Cross;
    }
    // maze画面叠加选中中线及本帧曲率、十字/环岛状态和串口TX状态。
    if (renderMaze) {
        // 单边调试：无论是否参与控制都画出该侧边线、内推中线和预瞄点。
        imgviz::drawPoints(vis, debugLeft, cv::Scalar(0, 255, 255), 2);
        imgviz::drawPoints(vis, debugRight, cv::Scalar(0, 255, 255), 2);
        if (!debugCenter.empty()) {
            std::vector<cv::Point> debugCenterImage;
            bird::transformBirdPointsToImage(debugCenter, debugCenterImage);
            imgviz::drawPoints(vis, debugCenterImage, cv::Scalar(255, 0, 255), 2);
        }
        if (hasDebugPreview) {
            const auto debugImage = bird::transformBirdPointToImage(debugPreview);
            cv::circle(vis, debugImage, 6, cv::Scalar(0, 255, 255), 2);
        }
        std::vector<cv::Point> selectedCenterImage;
        if (selectedCenter != nullptr) bird::transformBirdPointsToImage(*selectedCenter, selectedCenterImage);
        // 复用 Pure Pursuit 的目标点，反查失败时绘图函数会跳过标记。
        const auto previewImage = hasPreview && pp.valid ? bird::transformBirdPointToImage(previewPoint)
                                                         : cv::Point(-1, -1);
        debug_draw::drawMazeStatus(vis, state, ringState, pp, hasPreview, selectedCenterImage, previewImage,
                                   &result.wireObservation);
    }
    // 只向当前有订阅的调试窗口发送图像；没有请求时不编码 JPEG。
    if (renderMaze) remote.imshow("maze", vis);
    if (renderBird) remote.imshow("bird", birdView);
    if (remote.wants("mask") && !result.mask.empty()) remote.imshow("mask", result.mask);
    if (remote.wants("blue") && !result.blueMask.empty()) remote.imshow("blue", result.blueMask);
    if (saveBirdImage && renderBird) cv::imwrite("out_bird.png", birdView);
    result.overlay = vis; result.birdImage = birdView;
    if (!result.obstacles.overlay.empty()) remote.imshow("obstacles", result.obstacles.overlay);
    return result;
}
//

//./test_run "DistortionImage.jpg"
//./test_run "newtest_crop.jpg"
