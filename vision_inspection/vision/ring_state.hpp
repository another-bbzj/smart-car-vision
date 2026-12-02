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
// 环岛识别前置检查：统计边线长度与转角，结合整线直线度判断一侧是否呈长直道特征。
inline bool isLongStraight(const std::vector<cv::Point2f>& line)
{
    if (line.size() < 40) return false;

    // 只靠局部平均转角判断"直"，弯道边也可能混过去；再加弦长、最大偏离和
    // 首尾方向差三项几何约束，确保它描述的是一条真的直边。
    const std::size_t endIdx = std::min(line.size() - 1, std::size_t(40));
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
    if (maxDev > 10.f) return false;

    const cv::Point2f v0 = line[6] - line[0];
    const cv::Point2f v1 = line[endIdx] - line[endIdx - 6];
    const float len0 = static_cast<float>(cv::norm(v0));
    const float len1 = static_cast<float>(cv::norm(v1));
    if (len0 <= 1e-3f || len1 <= 1e-3f) return false;
    float cosEnd = v0.dot(v1) / (len0 * len1);
    cosEnd = std::max(-1.f, std::min(1.f, cosEnd));
    if (std::acos(cosEnd) * 180.f / static_cast<float>(CV_PI) > 18.f) return false;

    const int window = 4;
    const std::size_t end = std::min(line.size() - window, std::size_t(40));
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
// 判定"直道接近"的采样点数。独立常量，不随预瞄距离变化，
// 否则调预瞄会连带改变环岛判据（隐式耦合）。32 点 ≈ 160 鸟瞰像素。
constexpr std::size_t kStraightApproachSamples = 32;

// 两个预瞄距离内，两条边同向延伸且宽度接近标定值，才算真的在直道上接近路口。
inline bool straightApproach(const std::vector<cv::Point2f>& left,
                             const std::vector<cv::Point2f>& right)
{
    if (left.size() <= kStraightApproachSamples || right.size() <= kStraightApproachSamples) return false;
    const auto leftSpan = left[kStraightApproachSamples] - left.front();
    const auto rightSpan = right[kStraightApproachSamples] - right.front();
    // 采样点须整体朝车前方（y 减小）推进足够距离。
    if (-leftSpan.y < config::kLookahead || -rightSpan.y < config::kLookahead) return false;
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

// 入口识别阶段：一侧出现明显角点、另一侧保持长直线时，提出对应环岛候选。
// 十字直角角点与环岛入口候选分开：只让明显偏离 90° 的折角进入环岛状态。
// 75°..105° 留作直角排除带，特意让角度落在不确定带时“不判环岛”，
// 避免车身轻微倾斜/边线缺失把十字口误切到环岛中线策略。
constexpr float kRingEntryAcuteMinDeg = 40.f;
constexpr float kRingEntryAcuteMaxDeg = 60.f;
constexpr float kRingEntryObtuseMinDeg = 120.f;
constexpr float kRingEntryObtuseMaxDeg = 140.f;

// 在指定角度区间内找"局部峰值"拐点：只接受比相邻采样点转角更大的位置。
// 不加峰值约束时，一个直角拐点的过渡采样点会测出 45° 之类的中间值，
// 从而被误当成环岛角点（区间放宽后尤其明显）。
inline bool findPeakCorner(const std::vector<cv::Point2f>& line, float minDeg, float maxDeg,
                           int window, cv::Point2f& corner, float& angle) {
    if (line.size() < 2 * static_cast<std::size_t>(window) + 3) return false;
    const std::size_t end = std::min(line.size() - static_cast<std::size_t>(window) - 1,
                                     std::size_t(100));
    float best = 0.f;
    std::size_t bestIndex = 0;
    for (std::size_t i = static_cast<std::size_t>(window) + 1; i + 1 <= end; ++i) {
        const float a = cornerConfidenceDegrees(line, i, window);
        if (!(a >= minDeg && a <= maxDeg) || a <= best) continue;
        const float prev = cornerConfidenceDegrees(line, i - 1, window);
        const float next = cornerConfidenceDegrees(line, i + 1, window);
        if (a < prev || a < next) continue;  // 不是局部峰值 → 只是拐点的过渡采样
        best = a;
        bestIndex = i;
    }
    if (best <= 0.f) return false;
    corner = line[bestIndex];
    angle = best;
    return true;
}

inline bool findRingEntryCorner(const std::vector<cv::Point2f>& line,
                                cv::Point2f& corner, float& angle) {
    cv::Point2f acuteCorner, obtuseCorner;
    float acuteAngle = 0.f, obtuseAngle = 0.f;
    const bool acute = findPeakCorner(line, kRingEntryAcuteMinDeg, kRingEntryAcuteMaxDeg, 4,
                                      acuteCorner, acuteAngle);
    const bool obtuse = findPeakCorner(line, kRingEntryObtuseMinDeg, kRingEntryObtuseMaxDeg, 4,
                                       obtuseCorner, obtuseAngle);
    if (!acute && !obtuse) return false;
    if (obtuse && (!acute || obtuseAngle > acuteAngle)) {
        corner = obtuseCorner;
        angle = obtuseAngle;
    } else {
        corner = acuteCorner;
        angle = acuteAngle;
    }
    return true;
}

inline bool detectLeftRingBegin(
    const std::vector<cv::Point2f>& leftLine,
    const std::vector<cv::Point2f>& rightLine,
    cv::Point2f& corner)
{
    float angle = 0.f, otherAngle = 0.f;
    cv::Point2f otherCorner;
    const bool leftCorner = findRingEntryCorner(leftLine, corner, angle);
    const bool rightCorner = findCorner(rightLine, otherCorner, otherAngle);
    return leftCorner && !rightCorner && isLongStraight(rightLine);
}

inline bool detectRightRingBegin(
    const std::vector<cv::Point2f>& leftLine,
    const std::vector<cv::Point2f>& rightLine,
    cv::Point2f& corner)
{
    float angle = 0.f, otherAngle = 0.f;
    cv::Point2f otherCorner;
    const bool rightCorner = findRingEntryCorner(rightLine, corner, angle);
    const bool leftCorner = findCorner(leftLine, otherCorner, otherAngle);
    return rightCorner && !leftCorner && isLongStraight(leftLine);
}

// 环岛通过阶段机：入口确认 -> 入环 -> 环内运行 -> 出环 -> 直道恢复后退出。
struct RingStateMachine {
    RingState state = RingState::None;
    int lostFrames = 0;
    int recoveredFrames = 0;
    int turnFrames = 0;
    int outFrames = 0;
    int entryFrames = 0;
    int entrySide = 0;
    int straightFrames = 0;      // 入口/入环阶段"直道接近"连续帧数，用于撤销误判。
    int stateFrames = 0;         // 当前状态持续帧数，用于超时解锁。
    int curvedOuterFrames = 0;   // 入口阶段对侧外线呈弯道弧线的连续帧数。
    RingState update(bool leftBegin, bool rightBegin, bool leftCornerFound, bool rightCornerFound,
    const std::vector<cv::Point2f>& leftLine, const std::vector<cv::Point2f>& rightLine)
    {
        const RingState prevState = state;
        const std::size_t leftCount = leftLine.size(), rightCount = rightLine.size();
        const bool leftLost = leftCount < 20, rightLost = rightCount < 20;

        // 入口角点消失、双边连续恢复"直道接近"，且尚未确认内侧丢边时，
        // 撤销入口误判；入环阶段同向倾斜的双直边也不构成入环转弯。
        const bool atEntrance = state == RingState::LeftBegin || state == RingState::RightBegin;
        const bool entering = state == RingState::LeftIn || state == RingState::RightIn;
        if (!leftCornerFound && !rightCornerFound &&
            ((atEntrance && lostFrames < 2 && isLongStraight(leftLine) && isLongStraight(rightLine)) ||
             (entering && straightApproach(leftLine, rightLine)))) {
            if (++straightFrames >= 6) {
                *this = RingStateMachine{};
                return state;
            }
            if (entering) {
                turnFrames = 0;
                return state;
            }
        } else {
            straightFrames = 0;
        }

        // 入口候选阶段若对侧外线已连续 4 帧不是长直（普通急弯的特征），撤销防锁死。
        if (atEntrance) {
            const auto& outerLine = (state == RingState::LeftBegin) ? rightLine : leftLine;
            if (outerLine.size() >= 40 && !isLongStraight(outerLine)) {
                if (++curvedOuterFrames >= 4) {
                    *this = RingStateMachine{};
                    return state;
                }
            } else {
                curvedOuterFrames = 0;
            }
        } else {
            curvedOuterFrames = 0;
        }

        // 点序应从近到远；比较近端约 50 像素弧长处的横向变化。
        const bool rightBendsLeft = rightCount > 10 &&
            rightLine[10].y < rightLine[0].y - 20.f && rightLine[10].x < rightLine[0].x - 10.f;
        const bool leftBendsRight = leftCount > 10 &&
            leftLine[10].y < leftLine[0].y - 20.f && leftLine[10].x > leftLine[0].x + 10.f;

        cv::Point2f leftExit, rightExit;
        float leftAngle = 0.f, rightAngle = 0.f;
        // 必须先用 empty() 保护再取 front()：环岛内整条内侧边线消失是常态，
        // 对空 vector 调用 front() 是未定义行为（可能崩溃或读到垃圾值）。
        const bool leftExitNear = leftCornerFound && !leftLine.empty()
            && findCorner(leftLine, leftExit, leftAngle)
            && cv::norm(leftExit - leftLine.front()) < 130.f;
        const bool rightExitNear = rightCornerFound && !rightLine.empty()
            && findCorner(rightLine, rightExit, rightAngle)
            && cv::norm(rightExit - rightLine.front()) < 130.f;

        switch (state) {
        case RingState::None:
            lostFrames = recoveredFrames = turnFrames = outFrames = 0;
            {
                const int candidate = leftBegin && !rightBegin ? -1 : (rightBegin && !leftBegin ? 1 : 0);
                entryFrames = candidate != 0 && candidate == entrySide ? entryFrames + 1 : (candidate != 0 ? 1 : 0);
                entrySide = candidate;
                // 入口确认帧数：先用 2 帧试车，噪声大时改回 4。
                constexpr int kRingEntryConfirmFrames = 2;
                if (entryFrames >= kRingEntryConfirmFrames) {
                    state = candidate == -1 ? RingState::LeftBegin : RingState::RightBegin;
                    entryFrames = entrySide = 0;
                }
            }
            break;

        case RingState::LeftBegin:
            if (leftLost) {
                if (lostFrames < 2) ++lostFrames;
                recoveredFrames = 0;
            } else if (lostFrames >= 2 && leftCount >= 40) {
                if (++recoveredFrames >= 2) {
                    state = RingState::LeftIn;
                    lostFrames = recoveredFrames = 0;
                }
            } else {
                recoveredFrames = 0;
                if (lostFrames < 2) lostFrames = 0;
            }
            break;

        case RingState::RightBegin:
            if (rightLost) {
                if (lostFrames < 2) ++lostFrames;
                recoveredFrames = 0;
            } else if (lostFrames >= 2 && rightCount >= 40) {
                if (++recoveredFrames >= 2) {
                    state = RingState::RightIn;
                    lostFrames = recoveredFrames = 0;
                }
            } else {
                recoveredFrames = 0;
                if (lostFrames < 2) lostFrames = 0;
            }
            break;

        case RingState::LeftIn:
            turnFrames = rightBendsLeft ? turnFrames + 1 : 0;
            if (turnFrames >= 3) {
                state = RingState::LeftRunning;
                turnFrames = 0;
            }
            break;

        case RingState::RightIn:
            turnFrames = leftBendsRight ? turnFrames + 1 : 0;
            if (turnFrames >= 3) {
                state = RingState::RightRunning;
                turnFrames = 0;
            }
            break;

        case RingState::LeftRunning:
            outFrames = rightExitNear ? outFrames + 1 : 0;
            if (outFrames >= 2) {
                state = RingState::LeftOut;
                outFrames = 0;
            }
            break;

        case RingState::RightRunning:
            outFrames = leftExitNear ? outFrames + 1 : 0;
            if (outFrames >= 2) {
                state = RingState::RightOut;
                outFrames = 0;
            }
            break;

        case RingState::LeftOut:
            recoveredFrames = isLongStraight(rightLine) ? recoveredFrames + 1 : 0;
            if (recoveredFrames >= 2) {
                state = RingState::LeftEnd;
                recoveredFrames = 0;
            }
            break;

        case RingState::RightOut:
            recoveredFrames = isLongStraight(leftLine) ? recoveredFrames + 1 : 0;
            if (recoveredFrames >= 2) {
                state = RingState::RightEnd;
                recoveredFrames = 0;
            }
            break;

        case RingState::LeftEnd:
        case RingState::RightEnd:
            // End 阶段继续沿外侧直线，内侧必须先丢失再恢复才能退出。
            {
            const bool innerLost = state == RingState::LeftEnd ? leftLost : rightLost;
            const bool innerRecovered = (state == RingState::LeftEnd ? leftCount : rightCount) >= 40;
            const bool outerStraight = isLongStraight(state == RingState::LeftEnd ? rightLine : leftLine);
            if (innerLost) {
                if (lostFrames < 2) ++lostFrames;
                recoveredFrames = 0;
            } else if (lostFrames >= 2 && innerRecovered && outerStraight) {
                ++recoveredFrames;
            } else {
                recoveredFrames = 0;
                if (lostFrames < 2) lostFrames = 0;
            }
            if (recoveredFrames >= 3) {
                state = RingState::None;
                lostFrames = recoveredFrames = turnFrames = outFrames = 0;
            }
            }
            break;
        }

        // 状态切换时清零计数；Begin/End 停留过久说明已丢失环岛几何，强制解锁，
        // 否则状态机会一直卡住、车沿错误的中线跑出去。
        if (state != prevState) {
            stateFrames = 0;
            curvedOuterFrames = 0;
        } else if (state != RingState::None) {
            ++stateFrames;
            if ((state == RingState::LeftBegin || state == RingState::RightBegin ||
                 state == RingState::LeftEnd || state == RingState::RightEnd) &&
                stateFrames >= 120) {
                *this = RingStateMachine{};
                return state;
            }
        } else {
            stateFrames = 0;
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