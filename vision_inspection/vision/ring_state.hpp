#pragma once

#include <opencv2/opencv.hpp>
#include <cstddef>
#include "bird_view.hpp"
#include <algorithm>
namespace bird {

enum class RingState {
    None,
    LeftBegin,
    RightBegin,
    LeftIn,
    RightIn,
    LeftRunning,
    RightRunning,
    LeftOut,
    RightOut,
    LeftEnd,
    RightEnd
};

// 第 4 节三类状态机输入证据：明确区分强实测证据、单帧缺测、明确反证。
enum class RingEvidence {
    Missing = 0,
    Strong = 1,
    Contradictory = 2
};

// 第 4 节集中式进度角与无帧率依赖门限配置（统一原分散的 190°/245°/255°/275°/290°/300° 与按帧计数）。
struct RingProgressConfig {
    float finishArcStartDeg = 305.f; // 已锁出口、桥线消失时，允许用可见内弧完成剩余转角
    float finishArcEndDeg = 344.f;   // 此后优先接外墙，避免跟随内弧再次绕岛
    float finishArcMaxSec = 1.15f;   // 只延长有实测内边的阶段，不延长盲行预算
    float inConfirmWindowSec = 0.160f;        // IN -> RUNNING 两次实测时间窗口（夹 1 帧缺测不清零）
    float inMinYawDeg = 6.f;                  // IN -> RUNNING 有实测航向时的最小同向转角（拒 0.7° 假跃迁，兼顾 18 FPS 延迟）
    float exitWindowMinDeg = 190.f;           // RUNNING -> OUT 出口验证最小同向转角
    float exitMissOpenMinDeg = 255.f;         // RUNNING -> OUT 外边张开缺口兜底最小同向转角
    float runningDirectEndMinDeg = 245.f;     // RUNNING -> END 需叠加独立“已过出口”证据的最小转角
    float outStraightMinDeg = 275.f;          // OUT -> END 双边直道恢复最小同向转角
    float outOuterStraightMinDeg = 290.f;     // OUT -> END 外侧长直恢复最小同向转角（防反向出环）
    float fullCircleExitMinDeg = 300.f;       // 绕满整圈后外侧长直强制封口门限
    float minRunningBeforeForcedExitSec = 0.30f; // 替代原 stateFrames >= 10，与 15/18/30/60 FPS 无关
    float antiReentryDistM = 0.45f;           // 出环后按实际路程防重入距离（m）
    float antiReentryFallbackSec = 0.45f;     // 无里程时的防重入时间兜底（s）
    float offTrackLostSec = 0.20f;            // 跑飞丢线解锁时间（s，替代原 6 帧）
};
// 环岛识别前置检查：统计边线长度与转角，结合整线直线度判断一侧是否呈长直道特征。
inline bool isLongStraight(const std::vector<cv::Point2f>& line)
{
    if (line.size() < 40) return false;

    // 覆盖与角点搜索一致的前向范围（最多 65 点 ≈ 325 鸟瞰像素），
    // 避免 U 型弯/S 弯前段碰巧笔直而远端已经拐弯时被误判为长直边。
    const std::size_t endIdx = std::min(line.size() - 1, std::size_t(65));
    const cv::Point2f chord = line[endIdx] - line[0];
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (chordLen < 140.f) return false;

    const cv::Point2f u = chord / chordLen;
    float maxDev = 0.f;
    for (std::size_t i = 1; i < endIdx; ++i) {
        const cv::Point2f rel = line[i] - line[0];
        const float dev = std::abs(rel.x * u.y - rel.y * u.x);
        if (dev > maxDev) maxDev = dev;
    }
    if (maxDev > 13.f) return false;

    const cv::Point2f v0 = line[6] - line[0];
    const cv::Point2f v1 = line[endIdx] - line[endIdx - 6];
    const float len0 = static_cast<float>(cv::norm(v0));
    const float len1 = static_cast<float>(cv::norm(v1));
    if (len0 <= 1e-3f || len1 <= 1e-3f) return false;
    float cosEnd = v0.dot(v1) / (len0 * len1);
    cosEnd = std::max(-1.f, std::min(1.f, cosEnd));
    if (std::acos(cosEnd) * 180.f / static_cast<float>(CV_PI) > 18.f) return false;

    const int window = 4;
    const std::size_t end = std::min(line.size() - window, std::size_t(65));
    float angleSum = 0.f;
    int count = 0, sharpCount = 0;

    for (std::size_t i = window; i < end; ++i) {
        const float angle = turnAngleDegrees(line, i, window);
        angleSum += angle;
        ++count;
        if (angle > 20.f) ++sharpCount;
    }

    return count >= 20 && angleSum / count <= 10.f && sharpCount <= count / 5;
}

// 较短直边判定（20 点以上 ≈ 100 鸟瞰像素）：用于出环直道恢复与强制封口，
// 防止外侧边线只有 20~39 点时退化成丢线。
inline bool isShortStraight(const std::vector<cv::Point2f>& line)
{
    if (line.size() < 20) return false;
    const std::size_t endIdx = std::min(line.size() - 1, std::size_t(45));
    const cv::Point2f chord = line[endIdx] - line[0];
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (chordLen < 75.f || -chord.y < 55.f) return false;

    const cv::Point2f u = chord / chordLen;
    for (std::size_t i = 1; i < endIdx; ++i) {
        const cv::Point2f rel = line[i] - line[0];
        if (std::abs(rel.x * u.y - rel.y * u.x) > 10.f) return false;
    }
    const cv::Point2f v0 = line[5] - line[0];
    const cv::Point2f v1 = line[endIdx] - line[endIdx - 5];
    const float len0 = static_cast<float>(cv::norm(v0));
    const float len1 = static_cast<float>(cv::norm(v1));
    if (len0 <= 1e-3f || len1 <= 1e-3f) return false;
    const float cosEnd = std::clamp(v0.dot(v1) / (len0 * len1), -1.f, 1.f);
    return std::acos(cosEnd) * 180.f / static_cast<float>(CV_PI) <= 20.f;
}
// 判定"直道接近"的采样点数。独立常量，不随预瞄距离变化，
// 否则调预瞄会连带改变环岛判据（隐式耦合）。32 点 ≈ 160 鸟瞰像素。
constexpr std::size_t kStraightApproachSamples = 32;
// 32 点窗口内至少向前的像素数。不能用 config::kLookahead：
// 预瞄从 135 调到 200 后，5 px 重采样的 32 点最多只有 160 px，
// straightApproach 会恒为 false，环岛入口/出环“双边直道”判据全部失效
// （出环 OUT/END 长时间挂住，F407 继续发 Ring/环岛转速乃至进入失效保护）。
constexpr float kStraightApproachMinForwardPx = 120.f;

// 两个预瞄距离内，两条边同向延伸且宽度接近标定值，才算真的在直道上接近路口。
inline bool straightApproach(const std::vector<cv::Point2f>& left,
                             const std::vector<cv::Point2f>& right)
{
    if (left.size() <= kStraightApproachSamples || right.size() <= kStraightApproachSamples) return false;
    const auto leftSpan = left[kStraightApproachSamples] - left.front();
    const auto rightSpan = right[kStraightApproachSamples] - right.front();
    // 采样点须整体朝车前方（y 减小）推进足够距离。
    if (-leftSpan.y < kStraightApproachMinForwardPx ||
        -rightSpan.y < kStraightApproachMinForwardPx) return false;
    const auto direction = leftSpan + rightSpan;
    if (cv::norm(direction) <= 1e-3f) return false;
    const cv::Point2f normal = cv::Point2f(-direction.y, direction.x) / cv::norm(direction);
    const float width = (right.front() - left.front()).dot(normal);
    if (std::abs(width - 2.f * config::kRoadHalfWidth) > 0.5f * config::kRoadHalfWidth) return false;
    const float tolerance = 0.18f * config::kRoadHalfWidth;
    for (std::size_t i = 1; i <= kStraightApproachSamples; ++i) {
        if (std::abs((left[i] - left.front()).dot(normal)) > tolerance ||
            std::abs((right[i] - right.front()).dot(normal)) > tolerance) return false;
    }
    return true;
}

// 环岛入口允许直角。与十字的区别由对侧长直或双角点决定。
constexpr float kRingEntryMinDeg = 42.f;
constexpr float kRingEntryMaxDeg = 140.f;

// 在指定角度区间内找"局部峰值"拐点：只接受比相邻采样点转角更大的位置。
// outwardSide != 0 时额外强制向外张开（-1 左边向左张开，+1 右边向右张开），
// 并过滤平滑急弯（连续圆弧上每个点转角都很大，不具直道接缺口的局部折角特征）。
inline bool findPeakCorner(const std::vector<cv::Point2f>& line, float minDeg, float maxDeg,
                           int window, cv::Point2f& corner, float& angle, int outwardSide = 0) {
    if (window <= 0) return false;
    const auto w = static_cast<std::size_t>(window);
    if (line.size() < 2 * w + 1) return false;
    // 与 isLongStraight 一致只看近端 65 点，杜绝远端 U 型弯提前触发。
    const std::size_t end = std::min(line.size() - w - 1, std::size_t(65));
    float best = 0.f;
    std::size_t bestIndex = 0;
    for (std::size_t i = w; i <= end; ++i) {
        const float a = turnAngleDegrees(line, i, window);
        if (!(a >= minDeg && a <= maxDeg) || a <= best) continue;
        // 近侧边可能在角点后立刻出画，末端只和仍能计算到的邻点比较。
        if ((i > w && a < turnAngleDegrees(line, i - 1, window)) ||
            (i < end && a < turnAngleDegrees(line, i + 1, window))) continue;
        if (outwardSide != 0) {
            const cv::Point2f before = line[i] - line[i - w];
            const cv::Point2f after = line[i + w] - line[i];
            // 鸟瞰坐标 +x 向右、+y 向下：向左拐 cross < 0，向右拐 cross > 0。
            const float cross = before.x * after.y - before.y * after.x;
            if (static_cast<float>(outwardSide) * cross <= 0.f) continue;
            // 排除平滑急弯圆弧：真实环岛下拐点前段应基本平直，而非本身就在急转。
            if (i >= 2 * w) {
                const float preAngle = turnAngleDegrees(line, i - w, window);
                if (preAngle > 22.f && preAngle > 0.72f * a) continue;
            }
        }
        best = a;
        bestIndex = i;
    }
    if (best <= 0.f) return false;
    corner = line[bestIndex];
    angle = best;
    return true;
}

inline bool findRingEntryCorner(const std::vector<cv::Point2f>& line,
                                cv::Point2f& corner, float& angle, int outwardSide = 0) {
    return findPeakCorner(line, kRingEntryMinDeg, kRingEntryMaxDeg, 4, corner, angle, outwardSide);
}

// 校验环岛入口缺口几何：对侧长直须延伸超过角点，且角点之后环岛侧边线必须真正远离对侧直边
// （赛道宽度明显张开），从而把等宽的 U 型弯/S 弯彻底拦截。
inline bool ringMouthWidensOutward(const std::vector<cv::Point2f>& innerLine,
                                   const std::vector<cv::Point2f>& outerLine,
                                   const cv::Point2f& corner, bool leftRing)
{
    if (innerLine.size() < 9 || outerLine.size() < 40) return false;
    // 对侧长直边至少延伸到角点前方，排除"直道末端接普通急弯"。
    if (outerLine.back().y > corner.y - 10.f) return false;

    const std::size_t outerEnd = std::min(outerLine.size() - 1, std::size_t(65));
    const cv::Point2f chord = outerLine[outerEnd] - outerLine.front();
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (chordLen < 140.f) return false;
    // 指向环岛侧（从 outer 指向 inner）的单位法向。
    const float sideSign = leftRing ? -1.f : +1.f;
    const cv::Point2f toward = cv::Point2f(-chord.y, chord.x) * (sideSign / chordLen);

    const float cornerWidth = (corner - outerLine.front()).dot(toward);
    if (cornerWidth < 0.85f * config::kRoadHalfWidth ||
        cornerWidth > 3.6f * config::kRoadHalfWidth) return false;

    const auto at = std::find(innerLine.begin(), innerLine.end(), corner);
    if (at == innerLine.end()) return false;
    const std::size_t idx = static_cast<std::size_t>(std::distance(innerLine.begin(), at));
    if (idx + 3 >= innerLine.size()) return false;

    float maxAfterWidth = cornerWidth;
    const std::size_t checkEnd = std::min(innerLine.size() - 1, idx + 8);
    for (std::size_t j = idx + 3; j <= checkEnd; ++j) {
        const float w = (innerLine[j] - outerLine.front()).dot(toward);
        if (w > maxAfterWidth) maxAfterWidth = w;
    }
    return maxAfterWidth >= cornerWidth + 14.f;
}

inline bool detectLeftRingBegin(
    const std::vector<cv::Point2f>& leftLine,
    const std::vector<cv::Point2f>& rightLine,
    cv::Point2f& corner)
{
    float angle = 0.f, otherAngle = 0.f;
    cv::Point2f otherCorner;
    return isLongStraight(rightLine) &&
        findRingEntryCorner(leftLine, corner, angle, -1) &&
        !findRingEntryCorner(rightLine, otherCorner, otherAngle, 0) &&
        ringMouthWidensOutward(leftLine, rightLine, corner, true);
}

inline bool detectRightRingBegin(
    const std::vector<cv::Point2f>& leftLine,
    const std::vector<cv::Point2f>& rightLine,
    cv::Point2f& corner)
{
    float angle = 0.f, otherAngle = 0.f;
    cv::Point2f otherCorner;
    return isLongStraight(leftLine) &&
        findRingEntryCorner(rightLine, corner, angle, +1) &&
        !findRingEntryCorner(leftLine, otherCorner, otherAngle, 0) &&
        ringMouthWidensOutward(rightLine, leftLine, corner, false);
}

// 环岛通过阶段机：入口确认 -> 入环 -> 环内运行 -> 出环 -> 直道恢复后退出。
struct RingStateMachine {
    bool fastEntryCommitted = false; // 高速转向点已下发，等待底盘实际转向
    RingState state = RingState::None;
    int lostFrames = 0;
    int recoveredFrames = 0;
    int turnFrames = 0;
    int entryFrames = 0;
    int entrySide = 0;
    int straightFrames = 0;       // 入口/入环阶段"直道接近"连续帧数，用于撤销误判。
    int stateFrames = 0;          // 当前状态持续帧数，用于所有阶段超时防锁死。
    float stateTimeSec = 0.f;     // 当前状态真实持续时间（秒），确保 30fps / 60fps 行为一致！
    float lostTimeSec = 0.f;      // 连续丢线/无出环桥接真实持续时间（秒）。
    float recoveredTimeSec = 0.f; // 连续双边直道恢复真实持续时间（秒），防止 60fps 环内短直弦误退环。
    float oppositeBendTimeSec = 0.f;
    float outerStraightTimeSec = 0.f;
    float normalRoadTimeSec = 0.f;
    float straightTimeSec = 0.f;
    float curvedOuterTimeSec = 0.f;
    int curvedOuterFrames = 0;    // 入口阶段对侧外线呈弯道弧线的连续帧数。
    int oppositeBendFrames = 0;   // 入环/环内检测到反向弯道（如 S 弯误入）的连续帧数。
    int outerStraightFrames = 0;  // 环内/出环阶段外侧边线持续呈直道的连续帧数。
    int normalRoadFrames = 0;     // END 阶段双边恢复正常宽度的连续帧数（兼容出环后紧接弯道）。
    float accumYawDeg = 0.f;      // 自入环 IN 起沿环岛同向累计车头航向变化（度），大小环岛统一按角度门禁防早出/反出！
    float islandBearingDeg = 0.f; // 仅在岛心可靠时记录的车辆绕岛方位角估计（度，与车头航向分开记录）。
    float inConfirmAgeSec = 0.f;  // IN 阶段距上次 Strong 实测的时间（s，用于 160 ms 窗）。
    bool exitPassedEvidence = false; // RUNNING -> END 直跳所需的“已通过/见到出口”独立证据。
    RingProgressConfig cfg{};

    RingState update(bool leftBegin, bool rightBegin, bool leftCornerFound, bool rightCornerFound,
    const std::vector<cv::Point2f>& leftLine, const std::vector<cv::Point2f>& rightLine,
    bool upperGuideVisible = false, bool upperGuideNear = false,
    bool measuredInnerArc = false, bool measuredExit = false, bool measuredInTurn = true,
    bool rememberedMouth = false, bool entryCornerStillVisible = false, float dtSec = 1.f / 30.f,
    float dYawDeg = 0.f, bool yawTracked = false,
    RingEvidence inEvidence = RingEvidence::Missing, bool useExplicitInEvidence = false,
    bool exitCorridorVisible = false)
    {
        const float dt = (dtSec > 0.004f && dtSec < 0.2f) ? dtSec : (1.f / 30.f);
        const RingState prevState = state;
        const std::size_t leftCount = leftLine.size(), rightCount = rightLine.size();
        const bool leftLost = leftCount < 20, rightLost = rightCount < 20;
        if (yawTracked &&
            (state == RingState::LeftIn || state == RingState::RightIn ||
             state == RingState::LeftRunning || state == RingState::RightRunning ||
             state == RingState::LeftOut || state == RingState::RightOut)) {
            if (std::isfinite(dYawDeg)) {
                accumYawDeg = std::clamp(accumYawDeg + std::clamp(dYawDeg, -25.f, 25.f), -30.f, 540.f);
            }
        }

        // 入口角点消失并恢复双边长直时撤销入口误判；
        // rememberedMouth 在有效期内且无明确外墙弯曲时可维持 BEGIN 候选，但绝不强行推入 IN。
        const bool atEntrance = state == RingState::LeftBegin || state == RingState::RightBegin;
        const bool entering = state == RingState::LeftIn || state == RingState::RightIn;
        const bool entryCornerFound = state == RingState::LeftBegin ? leftCornerFound : rightCornerFound;
        if (!upperGuideVisible &&
            ((atEntrance && !entryCornerFound && !rememberedMouth && isLongStraight(leftLine) && isLongStraight(rightLine)) ||
             (entering && !leftCornerFound && !rightCornerFound && straightApproach(leftLine, rightLine)))) {
            ++straightFrames;
            straightTimeSec += dt;
            if (straightTimeSec >= (entering && fastEntryCommitted ? 0.25f : 0.165f)) {
                *this = RingStateMachine{};
                return state;
            }
            if (entering) {
                turnFrames = 0;
                inConfirmAgeSec = 0.f;
                lostFrames = 0;
                return state;
            }
        } else {
            straightFrames = 0;
            straightTimeSec = 0.f;
        }

        // 入口候选阶段若对侧外线连续 0.133s（30fps=4帧 / 60fps=8帧）不再笔直（普通 U 型弯/急弯特征），
        // 无论是否仍在记忆窗口内，一律立即撤销，防止误入环岛状态。
        if (atEntrance && !upperGuideVisible) {
            const auto& outerLine = (state == RingState::LeftBegin) ? rightLine : leftLine;
            const bool outerBent = (outerLine.size() >= 40 && !isLongStraight(outerLine)) ||
                (outerLine.size() >= 25 && outerLine.size() < 40 && !isShortStraight(outerLine));
            if (outerBent) {
                ++curvedOuterFrames;
                curvedOuterTimeSec += dt;
                if (curvedOuterTimeSec >= 0.132f) {
                    *this = RingStateMachine{};
                    return state;
                }
            } else {
                curvedOuterFrames = 0;
                curvedOuterTimeSec = 0.f;
            }
        } else {
            curvedOuterFrames = 0;
            curvedOuterTimeSec = 0.f;
        }

        // 点序应从近到远；比较近端约 50 像素弧长处的横向变化。
        const bool rightBendsLeft = rightCount > 10 &&
            rightLine[10].y < rightLine[0].y - 20.f && rightLine[10].x < rightLine[0].x - 10.f;
        const bool leftBendsRight = leftCount > 10 &&
            leftLine[10].y < leftLine[0].y - 20.f && leftLine[10].x > leftLine[0].x + 10.f;
        const bool leftBendsLeftStrong = leftCount > 10 &&
            leftLine[10].y < leftLine[0].y - 20.f && leftLine[10].x < leftLine[0].x - 18.f;
        const bool rightBendsRightStrong = rightCount > 10 &&
            rightLine[10].y < rightLine[0].y - 20.f && rightLine[10].x > rightLine[0].x + 18.f;
        const bool rightBendsLeftStrong = rightCount > 10 &&
            rightLine[10].y < rightLine[0].y - 20.f && rightLine[10].x < rightLine[0].x - 18.f;
        const bool leftBendsRightStrong = leftCount > 10 &&
            leftLine[10].y < leftLine[0].y - 20.f && leftLine[10].x > leftLine[0].x + 18.f;

        switch (state) {
        case RingState::None:
            lostFrames = recoveredFrames = turnFrames = 0;
            oppositeBendFrames = outerStraightFrames = normalRoadFrames = 0;
            {
                const int candidate = leftBegin && !rightBegin ? -1 : (rightBegin && !leftBegin ? 1 : 0);
                entryFrames = candidate != 0 && candidate == entrySide ? entryFrames + 1 : (candidate != 0 ? 1 : 0);
                entrySide = candidate;
                // 单帧满足强几何入口条件（外张角点 + 对侧全段长直 + 宽度扩张 + 视觉确认）即可进 BEGIN。
                constexpr int kRingEntryConfirmFrames = 1;
                if (entryFrames >= kRingEntryConfirmFrames) {
                    state = candidate == -1 ? RingState::LeftBegin : RingState::RightBegin;
                    entryFrames = entrySide = 0;
                }
            }
            break;

        case RingState::LeftBegin:
        case RingState::RightBegin: {
            const bool left = state == RingState::LeftBegin;
            // BEGIN 已确认入口方向。第一帧可控的近端路线直接转入。
            if (upperGuideVisible && upperGuideNear) {
                state = left ? RingState::LeftIn : RingState::RightIn;
            }
            break;
        }

        case RingState::LeftIn:
        case RingState::RightIn: {
            const bool left = state == RingState::LeftIn;
            const bool oppositeBend = left
                ? (!rightBendsLeft && ((leftBendsRightStrong && (rightLost || rightBendsRightStrong)) ||
                                       (leftLost && rightBendsRightStrong)))
                : (!leftBendsRight && ((rightBendsLeftStrong && (leftLost || leftBendsLeftStrong)) ||
                                       (rightLost && leftBendsLeftStrong)));
            oppositeBendFrames = oppositeBend ? oppositeBendFrames + 1 : 0;
            oppositeBendTimeSec = oppositeBend ? (oppositeBendTimeSec + dt) : 0.f;
            if (oppositeBendTimeSec >= 0.165f) {
                *this = RingStateMachine{};
                return state;
            }
            // 三类证据（强证据 / 缺测 / 明确反证）统一处理：
            //   - 160 ms 内两次有效实测推进 IN -> RUNNING，夹一帧缺测不清零；
            //   - 明确反证立刻清零 turnFrames；
            //   - 仅估计不推进；当实测航向可用时要求累计同向转角 >= inMinYawDeg，防 0.7° 早跳 RUNNING。
            RingEvidence ev = RingEvidence::Missing;
            if (useExplicitInEvidence) {
                ev = inEvidence;
            } else if (oppositeBend) {
                ev = RingEvidence::Contradictory;
            } else if (measuredInTurn) {
                const bool bend = measuredInnerArc || (left ? rightBendsLeft : leftBendsRight);
                ev = (bend && !entryCornerStillVisible) ? RingEvidence::Strong : RingEvidence::Contradictory;
            } else {
                ev = RingEvidence::Missing;
            }
            if (ev == RingEvidence::Strong && !entryCornerStillVisible) {
                if (turnFrames > 0 && inConfirmAgeSec > cfg.inConfirmWindowSec) {
                    turnFrames = 1;
                } else {
                    ++turnFrames;
                }
                inConfirmAgeSec = 0.f;
                lostFrames = 0;
            } else if (ev == RingEvidence::Contradictory || entryCornerStillVisible) {
                turnFrames = 0;
                inConfirmAgeSec = 0.f;
                lostFrames = 0;
            } else {
                // Missing：允许夹 1 帧缺测不清空；连续 2 帧缺测或超 160 ms 窗则清零。
                if (turnFrames > 0) {
                    inConfirmAgeSec += dt;
                    if (++lostFrames >= 2 || inConfirmAgeSec > cfg.inConfirmWindowSec) {
                        turnFrames = 0;
                        inConfirmAgeSec = 0.f;
                    }
                }
            }
            const int needTurns = (measuredInnerArc || useExplicitInEvidence) ? 2 : 3;
            const bool yawEnough = !yawTracked || accumYawDeg >= cfg.inMinYawDeg;
            // 仅 Strong 实测帧可推进 IN -> RUNNING；缺测/估计帧绝不推进状态机！
            if (ev == RingEvidence::Strong && turnFrames >= needTurns && yawEnough) {
                state = left ? RingState::LeftRunning : RingState::RightRunning;
                turnFrames = 0;
                inConfirmAgeSec = 0.f;
            }
            break;
        }

        case RingState::LeftRunning:
        case RingState::RightRunning: {
            const bool left = state == RingState::LeftRunning;
            const auto& innerLine = left ? leftLine : rightLine;
            const auto& outerLine = left ? rightLine : leftLine;
            if (measuredExit || (yawTracked && accumYawDeg >= cfg.exitWindowMinDeg && exitCorridorVisible)) {
                exitPassedEvidence = true;
            }
            // RUNNING -> END 直跳必须有独立“已通过出口”证据（或已绕满整圈），不能凭大环外弦长直跳过 OUT！
            const bool bothStraight = yawTracked
                ? (straightApproach(leftLine, rightLine) && isLongStraight(leftLine) && isLongStraight(rightLine) &&
                   accumYawDeg >= cfg.runningDirectEndMinDeg && (exitPassedEvidence || accumYawDeg >= cfg.fullCircleExitMinDeg))
                : (straightApproach(leftLine, rightLine) && isShortStraight(leftLine) && isShortStraight(rightLine));
            recoveredFrames = bothStraight ? recoveredFrames + 1 : 0;
            recoveredTimeSec = bothStraight ? (recoveredTimeSec + dt) : 0.f;
            lostFrames = leftLost && rightLost ? lostFrames + 1 : 0;
            lostTimeSec = (leftLost && rightLost) ? (lostTimeSec + dt) : 0.f;
            const bool oppositeBend = left
                ? (!rightBendsLeft && ((leftBendsRightStrong && (rightLost || rightBendsRightStrong)) ||
                                       (leftLost && rightBendsRightStrong)))
                : (!leftBendsRight && ((rightBendsLeftStrong && (leftLost || leftBendsLeftStrong)) ||
                                       (rightLost && leftBendsLeftStrong)));
            oppositeBendFrames = oppositeBend ? oppositeBendFrames + 1 : 0;
            oppositeBendTimeSec = oppositeBend ? (oppositeBendTimeSec + dt) : 0.f;
            const bool fullCircleExitStraight = yawTracked && accumYawDeg >= cfg.fullCircleExitMinDeg && isLongStraight(outerLine);
            const bool outerStr = (innerLine.size() < 12 && isLongStraight(outerLine)) || fullCircleExitStraight;
            outerStraightFrames = outerStr ? outerStraightFrames + 1 : 0;
            outerStraightTimeSec = outerStr ? (outerStraightTimeSec + dt) : 0.f;
            const bool yawReadyForExit = !yawTracked || accumYawDeg >= cfg.exitWindowMinDeg;
            // 第 4 节铁律：只有角度或仅丢外边不能单独触发 OUT；须同时存在出口走廊支持（或实测出口）。
            const bool missedExitOpening = yawTracked && accumYawDeg >= cfg.exitMissOpenMinDeg &&
                outerLine.size() < 20 && innerLine.size() >= 12 && exitCorridorVisible;
            const float outerStrLimit = (yawTracked && accumYawDeg < 220.f) ? 1.25f : 0.665f;
            const float lostLimit = yawTracked ? 0.65f : 0.399f;
            if ((measuredExit && yawReadyForExit) || missedExitOpening) {
                state = left ? RingState::LeftOut : RingState::RightOut;
            } else if (recoveredTimeSec >= 0.199f || (fullCircleExitStraight && outerStraightTimeSec >= 0.065f)) {
                state = left ? RingState::LeftEnd : RingState::RightEnd;
            } else if (oppositeBendTimeSec >= 0.199f || outerStraightTimeSec >= outerStrLimit || lostTimeSec >= lostLimit) {
                *this = RingStateMachine{};
            }
            break;
        }

        case RingState::LeftOut:
        case RingState::RightOut: {
            const bool left = state == RingState::LeftOut;
            const auto& outerLine = left ? rightLine : leftLine;
            // 防反向出环核心门禁：未转满 outOuterStraightMinDeg (290°) 前严禁仅凭 outerStraight 切 END。
            const bool yawReadyForEnd = !yawTracked || accumYawDeg >= cfg.outOuterStraightMinDeg;
            const bool onStraight = straightApproach(leftLine, rightLine) &&
                isShortStraight(leftLine) && isShortStraight(rightLine) &&
                (!yawTracked || accumYawDeg >= cfg.outStraightMinDeg);
            recoveredFrames = onStraight ? recoveredFrames + 1 : 0;
            recoveredTimeSec = onStraight ? (recoveredTimeSec + dt) : 0.f;
            lostFrames = !measuredExit ? lostFrames + 1 : 0;
            lostTimeSec = !measuredExit ? (lostTimeSec + dt) : 0.f;
            /* 上游简化库 OUT->END 只看“外侧长直连续 2 帧”，不看累计转角。
             * 但本车测试里仍有“内侧线还在、外侧却是长直”的反向入口场景，
             * 不能无条件放开。折中：只有实测出口成立且内侧线已经短到不足以
             * 做 straightApproach（≤32 点，真实出环最常见）时，外侧长直
             * 0.10 s 直接交 END；内侧线仍足够长时保留 yawReadyForEnd（290°）
             * 防早出/防反向。
             * 旧逻辑用 !measuredExit 把外侧长直完全排除，内侧线一消失就只剩
             * 双侧直道路径，OUT 会一直挂住，Ring 元素/环岛转速继续发，
             * F407 进入估计/盲行预算后停车。 */
            const auto& innerLine = left ? leftLine : rightLine;
            const bool outerStr = isLongStraight(outerLine) &&
                (yawReadyForEnd || (measuredExit && innerLine.size() <= kStraightApproachSamples &&
                                    (!yawTracked || accumYawDeg >= 280.f)));
            outerStraightFrames = outerStr ? outerStraightFrames + 1 : 0;
            outerStraightTimeSec = outerStr ? (outerStraightTimeSec + dt) : 0.f;
            const float outLostLimit = (yawTracked && accumYawDeg < 310.f) ? 0.85f : 0.399f;
            // 出口角点先消失时，有内弧才允许等待车头转正，有前向外墙才切到 END。
            const bool finishingTurn = yawTracked && exitPassedEvidence &&
                accumYawDeg >= cfg.finishArcStartDeg && accumYawDeg < cfg.finishArcEndDeg &&
                innerLine.size() >= 12 && lostTimeSec < cfg.finishArcMaxSec;
            const bool exitWallHandoff = yawTracked && exitPassedEvidence &&
                accumYawDeg >= cfg.finishArcEndDeg && lostTimeSec >= outLostLimit &&
                outerLine.size() >= 12 && outerLine[10].y < outerLine.front().y - 15.f;
            if (recoveredTimeSec >= 0.065f || outerStraightTimeSec >= 0.10f || exitWallHandoff) {
                state = left ? RingState::LeftEnd : RingState::RightEnd;
            } else if (!finishingTurn && lostTimeSec >= outLostLimit) {
                *this = RingStateMachine{};
            }
            break;
        }

        case RingState::LeftEnd:
        case RingState::RightEnd: {
            const bool onStraight = straightApproach(leftLine, rightLine) &&
                isShortStraight(leftLine) && isShortStraight(rightLine);
            recoveredFrames = onStraight ? recoveredFrames + 1 : 0;
            recoveredTimeSec = onStraight ? (recoveredTimeSec + dt) : 0.f;
            // 出环后若紧接弯道（如图2左端 90° 弯），必须确认双边都已真正越过环岛入口缺口（>=40 点 ≈ 200px）
            // 且近/中/远三处宽度均恢复正常，才允许退出封口；杜绝刚出环还对着入口缺口（L=27, R=166）就提前解除封口冲回环内！
            bool normalWidth = false;
            if (leftCount >= 40 && rightCount >= 40 && !leftCornerFound && !rightCornerFound) {
                const float nearW = rightLine.front().x - leftLine.front().x;
                const float midW = rightLine[15].x - leftLine[15].x;
                const float farW = rightLine[32].x - leftLine[32].x;
                const float nominal = 2.f * config::kRoadHalfWidth;
                normalWidth = std::abs(nearW - nominal) <= 0.55f * config::kRoadHalfWidth &&
                              std::abs(midW - nominal) <= 0.65f * config::kRoadHalfWidth &&
                              std::abs(farW - nominal) <= 0.75f * config::kRoadHalfWidth;
            }
            normalRoadFrames = normalWidth ? normalRoadFrames + 1 : 0;
            normalRoadTimeSec = normalWidth ? (normalRoadTimeSec + dt) : 0.f;
            /* 上游 END->NONE 用“内侧先丢、再恢复 + 外侧长直”约 3 帧。
             * 本车正常双边宽度连续 0.10 s（30 fps 约 3 帧、18 fps 约 2 帧）
             * 即认为已回到普通直道，避免出环后长时间保持环岛转速/PID。 */
            if (recoveredTimeSec >= 0.099f || normalRoadTimeSec >= 0.10f) {
                *this = RingStateMachine{};
            }
            break;
        }
        }

        // 状态切换时清零计数；**所有**环岛状态均按真实物理时间（秒）设超时上限，
        // 彻底消除 30fps / 60fps 帧率变化及 0.65~1.40 m/s 车速变化带来的提前超时退环！
        if (state != prevState) {
            stateFrames = 0;
            stateTimeSec = 0.f;
            lostTimeSec = 0.f;
            recoveredTimeSec = 0.f;
            oppositeBendTimeSec = 0.f;
            outerStraightTimeSec = 0.f;
            normalRoadTimeSec = 0.f;
            straightTimeSec = 0.f;
            curvedOuterTimeSec = 0.f;
            curvedOuterFrames = 0;
            oppositeBendFrames = 0;
            outerStraightFrames = 0;
            normalRoadFrames = 0;
            lostFrames = recoveredFrames = straightFrames = 0;
            if (state == RingState::None || state == RingState::LeftBegin || state == RingState::RightBegin) {
                accumYawDeg = 0.f;
                islandBearingDeg = 0.f;
                inConfirmAgeSec = 0.f;
                exitPassedEvidence = false;
            }
        } else if (state != RingState::None) {
            ++stateFrames;
            stateTimeSec += dt;
            // 适配大小环岛（大环 R=0.60..1.00m 周长 3.8..6.3m，低速 180rpm 需 8~11s）：
            // Running 上限扩至 16s，Out 上限扩至 3.67s，彻底避免大环岛半路超时复位！
            float maxSec = 65.f / 30.f;
            if (state == RingState::LeftIn || state == RingState::RightIn) maxSec = 70.f / 30.f;
            else if (state == RingState::LeftRunning || state == RingState::RightRunning) maxSec = 480.f / 30.f;
            else if (state == RingState::LeftOut || state == RingState::RightOut) maxSec = 110.f / 30.f;
            else if (state == RingState::LeftEnd || state == RingState::RightEnd) maxSec = 65.f / 30.f;
            if (stateTimeSec >= maxSec - 1e-4f) {
                *this = RingStateMachine{};
                return state;
            }
        } else {
            stateFrames = 0;
            stateTimeSec = 0.f;
            lostTimeSec = 0.f;
            recoveredTimeSec = 0.f;
            oppositeBendTimeSec = 0.f;
            outerStraightTimeSec = 0.f;
            normalRoadTimeSec = 0.f;
            straightTimeSec = 0.f;
            curvedOuterTimeSec = 0.f;
            accumYawDeg = 0.f;
            islandBearingDeg = 0.f;
            inConfirmAgeSec = 0.f;
            exitPassedEvidence = false;
        }

        return state;
    }
};

inline const char* ringStateName(RingState state)
{
    switch (state) {
    case RingState::None: return "RING_NONE";
    case RingState::LeftBegin: return "LEFT_BEGIN";
    case RingState::RightBegin: return "RIGHT_BEGIN";
    case RingState::LeftIn: return "LEFT_IN";
    case RingState::RightIn: return "RIGHT_IN";
    case RingState::LeftRunning: return "LEFT_RUNNING";
    case RingState::RightRunning: return "RIGHT_RUNNING";
    case RingState::LeftOut: return "LEFT_OUT";
    case RingState::RightOut: return "RIGHT_OUT";
    case RingState::LeftEnd: return "LEFT_END";
    case RingState::RightEnd: return "RIGHT_END";
    }
    return "UNKNOWN";
}

} // namespace bird
