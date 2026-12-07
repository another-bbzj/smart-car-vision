#pragma once

#include <opencv2/opencv.hpp>
#include <cstddef>
#include "bird_view.hpp"
//本文件中定义了十字路口状态机的枚举类型和类，包括状态的更新逻辑
namespace bird {

// 十字的直角判定区间。环岛入口只认 40°–60° / 120°–140°，
// 这里用 60°–120° 把中间整段（含原 60–65 / 115–120 空档）都算作十字，
// 两段边界相接不留未分类区间；落在边界上时十字优先。
constexpr float kCrossRightAngleMinDeg = 60.f;
constexpr float kCrossRightAngleMaxDeg = 120.f;

// 单侧是否存在直角角点。另一侧还没露出角点时，十字应当先进入状态，
// 而不是继续按"单侧角点 + 对侧长直"去判环岛。
inline bool hasRightAngleCorner(const std::vector<cv::Point2f>& line,
                                cv::Point2f& corner) {
    float angle = 0.f;
    return findCorner(line, corner, angle, 4, kCrossRightAngleMinDeg, kCrossRightAngleMaxDeg);
}

// 十字状态阶段：None 为普通巡线，Begin 为接近/确认，In 为通过路口内部。
enum class CrossState {
    None,   // CROSS_NONE：普通循迹
    Begin,  // CROSS_BEGIN：检测到十字角点
    In      // CROSS_IN：进入十字内部
};

// 按多帧检测、角点距离和边线暂失/恢复推进状态，避免单帧噪声直接切换。
struct CrossStateMachine {
    CrossState state = CrossState::None;

    int seenFrames = 0;
    int lostFrames = 0;
    int recoveredFrames = 0;
    int crossLostFrames = 0;
    bool sawBothLinesLost = false;
    int inFrames = 0;            // CROSS_IN 持续帧数，用于超时解锁。
    int straightInFrames = 0;    // 路口内双边恢复正常的连续帧数。
    float crossLostTimeSec = 0.f;
    float inTimeSec = 0.f;

    CrossState update(bool crossFound, const cv::Point2f& leftCorner,
        const cv::Point2f& rightCorner, const cv::Point2f& vehiclePoint,
        std::size_t leftCount, std::size_t rightCount, float dtSec = 1.f / 30.f)
    {
        const float dt = (dtSec > 0.004f && dtSec < 0.2f) ? dtSec : (1.f / 30.f);
        constexpr int confirmFrames = 2;
        constexpr float cornerNearPixels = 130.f;
        constexpr std::size_t shortLineCount = 20;
        constexpr int lostConfirmFrames = 2;
        constexpr int recoveredConfirmFrames = 3;

        const float leftDistance = static_cast<float>(cv::norm(leftCorner - vehiclePoint));
        const float rightDistance = static_cast<float>(cv::norm(rightCorner - vehiclePoint));

        const bool cornerNear =
            leftDistance < cornerNearPixels ||
            rightDistance < cornerNearPixels;

        const bool bothLinesShort =
            leftCount < shortLineCount &&
            rightCount < shortLineCount;

        switch (state) {
        case CrossState::None:
            crossLostFrames = 0;
            crossLostTimeSec = 0.f;

            if (crossFound) {
                ++seenFrames;
            } else {
                seenFrames = 0;
            }

            if (seenFrames >= confirmFrames) {
                state = CrossState::Begin;
                crossLostFrames = 0;
                crossLostTimeSec = 0.f;
            }
            break;

        case CrossState::Begin:
            if (crossFound) {
                crossLostFrames = 0;
                crossLostTimeSec = 0.f;

                if (cornerNear || bothLinesShort) {
                    state = CrossState::In;
                    inFrames = 0;
                    inTimeSec = 0.f;
                    straightInFrames = 0;
                }
            } else {
                ++crossLostFrames;
                crossLostTimeSec += dt;

                // 30fps 下 4 帧 = 0.133s，60fps 下约 8 帧，避免 60fps 低速接近圆角十字时过早退出 BEGIN。
                if (crossLostTimeSec >= 0.132f) {
                    seenFrames = 0;
                    crossLostFrames = 0;
                    crossLostTimeSec = 0.f;
                    state = CrossState::None;
                }
            }
            break;

        case CrossState::In:
            // 路口内双边恢复正常（有十字时就计数）：连续 6 帧说明已经穿过路口。
            ++inFrames;
            inTimeSec += dt;
            if (!crossFound && !bothLinesShort &&
                leftCount >= shortLineCount * 2 && rightCount >= shortLineCount * 2) {
                ++straightInFrames;
            } else {
                straightInFrames = 0;
            }

            if (bothLinesShort) {
                ++lostFrames;
                recoveredFrames = 0;

                if (lostFrames >= lostConfirmFrames) {
                    sawBothLinesLost = true;
                }
            } else {
                lostFrames = 0;

                if (sawBothLinesLost &&
                    leftCount >= shortLineCount &&
                    rightCount >= shortLineCount) {
                    ++recoveredFrames;
                } else {
                    recoveredFrames = 0;
                }
            }

            // 原判据要求"双边都丢过再恢复"；若某帧没触发双边丢失计数就会永久卡在路口内。
            // 因此再加两条出路：连续 6 帧双边正常，或 IN 累计 3.0s（30fps 90帧 / 60fps 180帧）超时。
            if ((sawBothLinesLost && recoveredFrames >= recoveredConfirmFrames) ||
                straightInFrames >= 6 || inTimeSec >= 2.99f) {
                state = CrossState::None;
                seenFrames = 0;
                lostFrames = 0;
                recoveredFrames = 0;
                sawBothLinesLost = false;
                inFrames = 0;
                inTimeSec = 0.f;
                straightInFrames = 0;
            }
            break;
        }

        return state;
    }
};

} // namespace bird