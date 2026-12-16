#include "ring_state.hpp"
#include "center_select.hpp"
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <vector>

// 断言失败立即退出，避免把越界访问或错误状态迁移当成可用结果。
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 构造一条从近到远、基本笔直且足够长的边线。
std::vector<cv::Point2f> straightEdge(float x) {
    std::vector<cv::Point2f> line;
    for (int i = 0; i < 60; ++i) line.emplace_back(x, 460.f - i * 5.f);
    return line;
}

// 把折线按与运行链路相同的 5 px 步长采样，保留折角两侧的检测窗口。
std::vector<cv::Point2f> sampledEdge(std::initializer_list<cv::Point2f> vertices) {
    return bird::resamplePoints(std::vector<cv::Point2f>(vertices), 5.f);
}

// 构造一条"先竖直向上、再按 deg 度折转"的边线，用于检验角度区间。
// outwardSign = -1 向左外张（左环岛），+1 向右外张（右环岛）。
// 折角两侧各留 120 px，保证 ±4 采样窗口能落在直线段上。
std::vector<cv::Point2f> kinkedEdge(float deg, float x = 150.f, float outwardSign = -1.f) {
    std::vector<cv::Point2f> v{{x, 460.f}, {x, 340.f}};
    const float rad = deg * static_cast<float>(CV_PI) / 180.f;
    const cv::Point2f dir(outwardSign * std::sin(rad), -std::cos(rad));
    for (int i = 1; i <= 24; ++i)
        v.emplace_back(x + dir.x * i * 5.f, 340.f + dir.y * i * 5.f);
    return bird::resamplePoints(v, 5.f);
}

// 构造一条模拟图3 U型弯/S弯的等宽弯道左右边线：两侧同步向右弯，宽度恒定 192 px。
std::pair<std::vector<cv::Point2f>, std::vector<cv::Point2f>>
uTurnEdges(float innerRadius = 60.f, float leadStraight = 110.f) {
    std::vector<cv::Point2f> left, right;
    const float roadW = 2.f * config::kRoadHalfWidth;
    const float cx = 396.f + innerRadius;
    const float cy = 460.f - leadStraight;
    for (float y = 460.f; y >= cy; y -= 5.f) {
        left.emplace_back(cx - innerRadius - roadW, y);
        right.emplace_back(cx - innerRadius, y);
    }
    const float outerRadius = innerRadius + roadW;
    for (int i = 1; i <= 45; ++i) {
        const float th = i * 5.f / innerRadius;
        if (th > static_cast<float>(CV_PI) * 0.9f) break;
        right.emplace_back(cx - innerRadius * std::cos(th), cy - innerRadius * std::sin(th));
    }
    for (int i = 1; i <= 80; ++i) {
        const float th = i * 5.f / outerRadius;
        if (th > static_cast<float>(CV_PI) * 0.9f) break;
        left.emplace_back(cx - outerRadius * std::cos(th), cy - outerRadius * std::sin(th));
    }
    return {bird::resamplePoints(left, 5.f), bird::resamplePoints(right, 5.f)};
}

int main() {
    try {
        // 环岛内整条边线消失是常态：这里用空边线驱动状态机，
        // 旧实现会在 leftLine.front()/rightLine.front() 上越界访问。
        const std::vector<cv::Point2f> empty;
        const auto left = straightEdge(150.f);
        const auto right = straightEdge(450.f);
        for (bool isLeft : {false, true}) {
            for (float yaw : {279.f, 280.f}) {
                bird::RingStateMachine measured;
                const auto outState = isLeft ? bird::RingState::LeftOut : bird::RingState::RightOut;
                const auto endState = isLeft ? bird::RingState::LeftEnd : bird::RingState::RightEnd;
                measured.state = outState;
                measured.accumYawDeg = yaw;
                for (int i = 0; i < 2; ++i)
                    measured.update(false, false, false, false, isLeft ? empty : left, isLeft ? right : empty,
                                    false, false, false, true, false, false, false, 0.055f, 0.f, true);
                check(measured.state == (yaw < 280.f ? outState : endState),
                      "measured exit with only an outer wall waits for 280 degrees");
            }
            bird::RingStateMachine out;
            out.state = isLeft ? bird::RingState::LeftOut : bird::RingState::RightOut;
            out.accumYawDeg = 320.f;
            out.exitPassedEvidence = true;
            out.lostTimeSec = 0.38f;
            out.update(false, false, false, false, isLeft ? left : empty, isLeft ? empty : right,
                       false, false, false, false, false, false, false, 0.055f, 0.f, true);
            check(out.state == (isLeft ? bird::RingState::LeftOut : bird::RingState::RightOut),
                  "Confirmed exit keeps OUT with real inner wall while heading is unfinished");
            out.update(false, false, false, false, empty, empty, false, false, false, false,
                       false, false, false, 0.055f, 0.f, true);
            check(out.state == bird::RingState::None, "No extra blind budget after both walls disappear");
            for (bool confirmed : {false, true}) {
                bird::RingStateMachine m;
                m.state = isLeft ? bird::RingState::LeftOut : bird::RingState::RightOut;
                m.accumYawDeg = 345.f;
                m.exitPassedEvidence = confirmed;
                const auto wall = kinkedEdge(50.f);
                m.lostTimeSec = 0.38f;
                m.update(false, false, false, false, isLeft ? empty : wall, isLeft ? wall : empty,
                         false, false, false, false, false, false, false, 0.055f, 0.f, true);
                const auto end = isLeft ? bird::RingState::LeftEnd : bird::RingState::RightEnd;
                check(m.state == (confirmed ? end : bird::RingState::None),
                      "Late exit handoff needs prior exit evidence and a forward outer wall");
            }
        }

        // 允许直角入环，双侧匹配角点仍优先判断为十字。
        const auto rightAngle = kinkedEdge(90.f, 150.f, -1.f);
        const auto ringAcute = kinkedEdge(50.f, 150.f, -1.f);
        const auto ringObtuse = kinkedEdge(130.f, 150.f, -1.f);
        const auto rightEntry = kinkedEdge(90.f, 450.f, +1.f);
        const auto inwardLeftBend = kinkedEdge(70.f, 150.f, +1.f);
        const auto inwardRightBend = kinkedEdge(70.f, 450.f, -1.f);
        cv::Point2f corner;
        float detectedAngle = 0.f;
        check(bird::findCorner(rightAngle, corner, detectedAngle),
              "generic corner detection still recognizes a right-angle cross corner");
        check(bird::detectLeftRingBegin(rightAngle, right, corner),
              "left right-angle corner plus a long right edge is a left-ring candidate");
        check(bird::detectRightRingBegin(left, rightEntry, corner),
              "right right-angle corner plus a long left edge is a right-ring candidate");
        cv::Point2f crossLeft, crossRight;
        check(bird::detectCross(rightAngle, rightEntry, crossLeft, crossRight) &&
              !bird::detectLeftRingBegin(rightAngle, rightEntry, corner) &&
              !bird::detectRightRingBegin(rightAngle, rightEntry, corner),
              "aligned corners on both sides are a cross, not a ring candidate");
        check(!bird::detectLeftRingBegin(rightAngle, empty, corner) &&
              !bird::detectCross(rightAngle, empty, crossLeft, crossRight),
              "a corner without an opposite edge is not enough for either element");
        check(bird::detectLeftRingBegin(ringAcute, right, corner),
              "acute ring-like corner with an opposite straight edge is still accepted");
        check(bird::detectLeftRingBegin(ringObtuse, right, corner),
              "obtuse ring-like corner with an opposite straight edge is still accepted");
        check(!bird::detectLeftRingBegin(ringAcute, rightEntry, corner),
              "corners on both sides still veto ring classification");
        check(!bird::detectLeftRingBegin(left, right, corner),
              "parallel straight edges alone do not form a ring entrance");
        // 向内弯折（普通急弯）和图3等宽 U 型弯/S 弯绝不可误判为环岛入口。
        check(!bird::detectLeftRingBegin(inwardLeftBend, right, corner) &&
              !bird::detectRightRingBegin(left, inwardRightBend, corner),
              "inward-turning bends are rejected as ring entrances");
        {
            const auto [uLeft, uRight] = uTurnEdges(55.f, 110.f);
            check(!bird::detectLeftRingBegin(uLeft, uRight, corner) &&
                  !bird::detectRightRingBegin(uLeft, uRight, corner),
                  "constant-width U-turn hairpin (Fig.3) is not classified as a ring");
            const auto [tightLeft, tightRight] = uTurnEdges(35.f, 160.f);
            check(!bird::detectLeftRingBegin(tightLeft, tightRight, corner) &&
                  !bird::detectRightRingBegin(tightLeft, tightRight, corner),
                  "tight U-turn after straight lead-in is not classified as a ring");
        }
        bird::RingStateMachine entryMachine;
        entryMachine.update(bird::detectLeftRingBegin(ringAcute, right, corner),
                            false, true, false, ringAcute, right);
        check(entryMachine.state == bird::RingState::LeftBegin, "first valid ring frame enters LEFT_BEGIN");
        for (bool leftRing : {true, false}) {
            const auto begin = leftRing ? bird::RingState::LeftBegin : bird::RingState::RightBegin;
            const auto in = leftRing ? bird::RingState::LeftIn : bird::RingState::RightIn;
            bird::RingStateMachine measured;
            measured.state = begin;
            const auto frame = [&](bool near, bool visible = true) {
                return measured.update(false, false, false, false,
                    leftRing ? empty : left, leftRing ? right : empty, visible, near);
            };
            check(frame(false) == begin, "far upper guide stays in the approach state");
            check(frame(false, false) == begin, "a missing opening never commits the turn");
            check(frame(true) == in, "the first verified close opening immediately enters the ring");
            const auto running = leftRing ? bird::RingState::LeftRunning : bird::RingState::RightRunning;
            const auto out = leftRing ? bird::RingState::LeftOut : bird::RingState::RightOut;
            const auto end = leftRing ? bird::RingState::LeftEnd : bird::RingState::RightEnd;
            const auto phase = [&](bool innerArc, bool outlet) {
                return measured.update(false, false, true, true, leftRing ? ringAcute : left,
                                       leftRing ? right : rightEntry, false, false, innerArc, outlet);
            };
            check(phase(true, true) == in && phase(true, true) == running,
                  "inward arc must be tracked before an outlet can affect the ring state");
            check(phase(false, false) == running && phase(false, false) == running,
                  "an outer corner without a verified exit keeps the running state");
            check(phase(false, true) == out,
                  "one complete measured two-sided exit advances running to out");
            check(measured.update(false, false, false, false, empty, empty) == out,
                  "missing the exit in the next frame does not drop the exit phase");
            const auto straightL = straightEdge(204.f), straightR = straightEdge(396.f);
            for (int i = 0; i < 2; ++i)
                check(measured.update(false, false, false, false, leftRing ? empty : straightL,
                                      leftRing ? straightR : empty) == out,
                      "one outside straight edge cannot end the exit phase");
            for (int i = 0; i < 2; ++i)
                measured.update(false, false, false, false, straightL, straightR);
            check(measured.state == end, "exit straight recovery reaches END");
            for (int i = 0; i < 3; ++i)
                measured.update(false, false, false, false, straightL, straightR);
            check(measured.state == bird::RingState::None,
                  "END clears after the two straight edges recover, without an artificial dropout");
            measured.state = running;
            for (int i = 0; i < 6; ++i)
                measured.update(false, false, false, false, straightL, straightR);
            check(measured.state == end, "verified exit straights recover even if the outlet corner was missed");
        }

        bird::RingStateMachine machine;
        // 连续上报左侧入口候选，进入 LeftBegin。
        for (int i = 0; i < 5; ++i) machine.update(true, false, false, false, left, right);
        check(machine.state == bird::RingState::LeftBegin, "left entry candidate reaches LEFT_BEGIN");

        // 之后左右边线都完全消失（路口/环岛内部），旧实现在这里越界。
        for (int i = 0; i < 10; ++i) machine.update(false, false, false, false, empty, empty);
        check(machine.state == bird::RingState::LeftBegin,
              "empty edges are handled without touching front() and do not leave LEFT_BEGIN");

        // 右侧同样验证一次。
        bird::RingStateMachine rightMachine;
        for (int i = 0; i < 5; ++i) rightMachine.update(false, true, false, false, left, right);
        check(rightMachine.state == bird::RingState::RightBegin, "right entry candidate reaches RIGHT_BEGIN");
        for (int i = 0; i < 10; ++i) rightMachine.update(false, false, false, false, empty, empty);
        check(rightMachine.state == bird::RingState::RightBegin,
              "empty edges are handled in RIGHT_BEGIN as well");

        // 只有一边为空、另一边正常时也必须安全。
        for (int i = 0; i < 5; ++i) machine.update(true, false, true, false, empty, right);
        check(machine.state == bird::RingState::LeftBegin, "one empty edge with a corner flag stays safe");

        // 长直道判定对空线和短线的既有行为不变。
        check(!bird::isLongStraight(empty), "empty edge is not a long straight");
        check(!bird::isLongStraight(std::vector<cv::Point2f>{{0.f, 0.f}}), "single-point edge is not a long straight");
        check(bird::isLongStraight(left), "long straight edge is still detected");

        // 环岛必须能自己退出：入口误判要能撤销，Begin/End 停留过久要强制解锁。
        {
            // 入口阶段对侧外线连续不是长直（普通急弯）→ 即使仍有 mouth 记忆也要撤销环岛。
            bird::RingStateMachine aborted;
            for (int i = 0; i < 4; ++i) aborted.update(true, false, false, false, left, right);
            check(aborted.state == bird::RingState::LeftBegin, "ring entrance reached LEFT_BEGIN");
            std::vector<cv::Point2f> curved;
            for (int i = 0; i < 60; ++i) curved.emplace_back(450.f + 0.03f * i * i, 460.f - i * 5.f);
            for (int i = 0; i < 4 && aborted.state != bird::RingState::None; ++i)
                aborted.update(false, false, false, false, left, curved, false, false, false, false, true, true);
            check(aborted.state == bird::RingState::None,
                  "a curving outer edge cancels a false ring entrance even with remembered mouth");

            // Begin 停留过久 → 强制解锁，避免状态机锁死。
            bird::RingStateMachine stuck;
            for (int i = 0; i < 4; ++i) stuck.update(true, false, false, false, left, right);
            for (int i = 0; i < 130 && stuck.state != bird::RingState::None; ++i)
                stuck.update(false, false, true, true, left, right);
            check(stuck.state == bird::RingState::None, "LEFT_BEGIN unlocks by frame timeout");

            // IN 与 RUNNING 同样必须有防锁死机制：超时（按 30fps 标定，适配大小环岛）或反向急弯（S弯误入）自动退出。
            bird::RingStateMachine stuckIn;
            stuckIn.state = bird::RingState::RightIn;
            for (int i = 0; i < 75 && stuckIn.state != bird::RingState::None; ++i)
                stuckIn.update(false, false, false, false, left, right, false, false, false, false, false);
            check(stuckIn.state == bird::RingState::None, "RIGHT_IN unlocks by frame timeout");

            bird::RingStateMachine stuckRun;
            stuckRun.state = bird::RingState::LeftRunning;
            for (int i = 0; i < 490 && stuckRun.state != bird::RingState::None; ++i)
                stuckRun.update(false, false, true, true, left, right);
            check(stuckRun.state == bird::RingState::None, "LEFT_RUNNING unlocks by frame timeout");

            bird::RingStateMachine sBendEscape;
            sBendEscape.state = bird::RingState::LeftRunning;
            std::vector<cv::Point2f> bendRightL, bendRightR;
            for (int i = 0; i < 30; ++i) {
                bendRightL.emplace_back(200.f + i * 3.f, 460.f - i * 5.f);
                bendRightR.emplace_back(392.f + i * 3.f, 460.f - i * 5.f);
            }
            for (int i = 0; i < 6 && sBendEscape.state != bird::RingState::None; ++i)
                sBendEscape.update(false, false, false, false, bendRightL, bendRightR);
            check(sBendEscape.state == bird::RingState::None,
                  "sustained opposite-direction bend (S-bend) escapes LEFT_RUNNING immediately");
            // 借鉴 icar-pd：进入环岛时若上分叉角点（spurroad / 顶部外环角）仍在前方可见，
            // 状态机必须保持在 IN 阶段继续外边拉线，不可提前切入 RUNNING 导致转不过去。
            bird::RingStateMachine holdIn;
            holdIn.state = bird::RingState::RightIn;
            for (int i = 0; i < 6; ++i)
                holdIn.update(false, false, false, false, left, right, true, true, true, false, true, false, true);
            check(holdIn.state == bird::RingState::RightIn,
                  "visible upper entry corner holds RIGHT_IN instead of jumping prematurely to RUNNING");
            holdIn.update(false, false, false, false, left, right, false, false, true, false, true, false, false);
            holdIn.update(false, false, false, false, left, right, false, false, true, false, true, false, false);
            check(holdIn.state == bird::RingState::RightRunning,
                  "once upper entry corner clears, measured inner turns advance RIGHT_IN to RIGHT_RUNNING");

            // 实车视频回归：LEFT_OUT 冲出赛道连续 10 帧丢边无有效出口时立即解锁回 RING_NONE。
            bird::RingStateMachine stuckOut;
            stuckOut.state = bird::RingState::LeftOut;
            for (int i = 0; i < 12 && stuckOut.state != bird::RingState::None; ++i)
                stuckOut.update(false, false, false, false, empty, empty, false, false, false, false);
            check(stuckOut.state == bird::RingState::None,
                  "LEFT_OUT unlocks cleanly after 10 consecutive lost-track frames");

            // 录屏回归：边线仍在（路面清晰）但出环桥接连续 12 帧测不到，也必须解锁回普通巡线。
            bird::RingStateMachine deadZone;
            deadZone.state = bird::RingState::LeftOut;
            std::vector<cv::Point2f> wedge;
            for (int i = 0; i < 30; ++i) wedge.emplace_back(500.f - i * 4.f, 460.f - i * 3.f);
            for (int i = 0; i < 11; ++i)
                deadZone.update(false, false, false, false, empty, wedge, false, false, false, false);
            check(deadZone.state == bird::RingState::LeftOut, "LEFT_OUT tolerates 11 unmeasured frames");
            deadZone.update(false, false, false, false, empty, wedge, false, false, false, false);
            check(deadZone.state == bird::RingState::None,
                  "LEFT_OUT with visible but unusable edges releases after 12 frames instead of a dead zone");
            // 大小环岛航向积分角门禁回归（修复图2大环岛早出/反向出环 + >6s 不超时）：
            // 1) 大环岛低速运行 9.0 秒（270 帧 @ 30fps）且仅转过 170° 时，绝不超时退环，也绝不因单次假出口或直边弦提前切出；
            // 2) 转至 220° 切入 RIGHT_OUT 后，在 ~260°（未满 290°）即使外侧直边短暂变直（入口墙），也绝不跳入 RIGHT_END 反向出环；
            // 3) 转满 >=295° 后外侧回直，平滑切入 RIGHT_END 完成正常出环。
            bird::RingStateMachine largeRing;
            largeRing.state = bird::RingState::RightRunning;
            std::vector<cv::Point2f> rightArcL, rightArcR;
            for (int i = 0; i < 40; ++i) {
                const float th = i * 0.025f;
                rightArcL.emplace_back(150.f + 160.f * (1.f - std::cos(th)), 460.f - 160.f * std::sin(th));
                rightArcR.emplace_back(342.f + 100.f * (1.f - std::cos(th)), 460.f - 100.f * std::sin(th));
            }
            for (int i = 0; i < 270; ++i) {
                largeRing.update(false, false, false, false, rightArcL, rightArcR,
                                 false, false, true, false, true, false, false,
                                 1.f / 30.f, 170.f / 270.f, true);
            }
            check(largeRing.state == bird::RingState::RightRunning && largeRing.accumYawDeg >= 165.f,
                  "large roundabout (>9s duration, 170 deg yaw) stays in RIGHT_RUNNING without timing out");
            // 170° < 190° 时即使闪出假出口也不允许早出；推进至 210° 后允许进 RIGHT_OUT。
            largeRing.update(false, false, true, false, rightArcL, rightArcR,
                             false, false, false, true, true, false, false, 1.f / 30.f, 0.f, true);
            check(largeRing.state == bird::RingState::RightRunning,
                  "false outlet before 190 deg yaw cannot trigger premature RIGHT_OUT");
            for (int i = 0; i < 10; ++i)
                largeRing.update(false, false, false, false, rightArcL, rightArcR,
                                 false, false, true, false, true, false, false, 1.f / 30.f, 4.5f, true);
            largeRing.update(false, false, true, false, rightArcL, rightArcR,
                             false, false, false, true, true, false, false, 1.f / 30.f, 2.f, true);
            check(largeRing.state == bird::RingState::RightOut,
                  "measured outlet past 190 deg yaw advances large roundabout to RIGHT_OUT");
            // 累计 260° 时外侧左边线出现长直（图2误抓入口直道），未满 290° 严禁切入 RIGHT_END！
            for (int i = 0; i < 8; ++i)
                largeRing.update(false, false, false, false, left, empty,
                                 false, false, false, false, true, false, false, 1.f / 30.f, 5.f, true);
            check(largeRing.state == bird::RingState::RightOut,
                  "outer straight at ~255 deg yaw cannot prematurely trigger RIGHT_END into wrong-way entry");
            // 累计越过 295° 后外侧回直，顺利进入 RIGHT_END！
            for (int i = 0; i < 12; ++i)
                largeRing.update(false, false, false, false, left, empty,
                                 false, false, false, false, true, false, false, 1.f / 30.f, 5.f, true);
            check(largeRing.state == bird::RingState::RightEnd,
                  "outer straight past 295 deg yaw cleanly advances RIGHT_OUT to RIGHT_END");
        }

        // 环岛选线回退：内侧中线过短时改用外侧中线，而不是完全丢失。
        {
            const std::vector<cv::Point2f> longCenter(20, cv::Point2f(300.f, 400.f));
            const std::vector<cv::Point2f> shortCenter(3, cv::Point2f(320.f, 400.f));
            const auto running = bird::selectRingCenter(bird::RingState::LeftRunning, shortCenter, longCenter);
            check(running.line == &longCenter &&
                  std::string(running.side) == "RIGHT_RING_OUTER",
                  "left-running ring falls back to the outer centre when the inner one is short");
            const auto begin = bird::selectRingCenter(bird::RingState::LeftIn,
                                                      std::vector<cv::Point2f>{}, longCenter);
            check(begin.line == &longCenter && std::string(begin.side) == "RIGHT_RING_FB",
                  "ring selection falls back to whichever centre still exists");
        }

        // 第 4 节镜像序列测试：三类证据（Strong / Missing / Contradictory）、记忆口门、出口一闪、15/18/30/60 FPS 里程对齐一致性。
        for (bool leftRing : {true, false}) {
            const auto begin = leftRing ? bird::RingState::LeftBegin : bird::RingState::RightBegin;
            const auto in = leftRing ? bird::RingState::LeftIn : bird::RingState::RightIn;
            const auto running = leftRing ? bird::RingState::LeftRunning : bird::RingState::RightRunning;
            const auto out = leftRing ? bird::RingState::LeftOut : bird::RingState::RightOut;
            const auto end = leftRing ? bird::RingState::LeftEnd : bird::RingState::RightEnd;
            const auto& innerArc = leftRing ? ringAcute : left;
            const auto& outerWall = leftRing ? right : rightEntry;

            // 1) 强 -> 缺 -> 强（160 ms 窗内）推进 IN -> RUNNING
            bird::RingStateMachine sms;
            sms.state = in;
            sms.accumYawDeg = 18.f;
            sms.update(false, false, false, false, innerArc, outerWall, false, false, true, false, true,
                       false, false, 0.055f, 3.f, true, bird::RingEvidence::Strong, true, false);
            check(sms.state == in && sms.turnFrames == 1,
                  "Strong #1 in IN records 1st confirmation without jumping early");
            sms.update(false, false, false, false, empty, empty, false, false, false, false, false,
                       false, false, 0.055f, 3.f, true, bird::RingEvidence::Missing, true, false);
            check(sms.state == in && sms.turnFrames == 1,
                  "Missing frame between two Strong observations preserves turnFrames inside 160 ms window");
            sms.update(false, false, false, false, innerArc, outerWall, false, false, true, false, true,
                       false, false, 0.055f, 3.f, true, bird::RingEvidence::Strong, true, false);
            check(sms.state == running,
                  "Strong-Missing-Strong within 160 ms advances mirrored IN -> RUNNING");

            // 2) 强 -> 反 -> 强：反证立即清零，不会两次误进 RUNNING
            bird::RingStateMachine scs;
            scs.state = in;
            scs.accumYawDeg = 18.f;
            scs.update(false, false, false, false, innerArc, outerWall, false, false, true, false, true,
                       false, false, 0.033f, 2.f, true, bird::RingEvidence::Strong, true, false);
            check(scs.turnFrames == 1, "Strong sets turnFrames=1 before contradictory frame");
            scs.update(false, false, false, false, innerArc, outerWall, false, false, false, false, true,
                       false, false, 0.033f, 0.f, true, bird::RingEvidence::Contradictory, true, false);
            check(scs.state == in && scs.turnFrames == 0,
                  "Contradictory evidence immediately clears IN turnFrames");
            scs.update(false, false, false, false, innerArc, outerWall, false, false, true, false, true,
                       false, false, 0.033f, 2.f, true, bird::RingEvidence::Strong, true, false);
            check(scs.state == in && scs.turnFrames == 1,
                  "Strong-Contradictory-Strong does not jump prematurely to RUNNING");

            // 3) 入口未打开但圆岛可见（upperGuideVisible=true, upperGuideNear=false）+ rememberedMouth 维持 BEGIN 不穿封闭内墙
            bird::RingStateMachine memBegin;
            memBegin.state = begin;
            for (int i = 0; i < 6; ++i) {
                memBegin.update(false, false, false, false, left, right, true, false, false, false, false,
                                true, false, 0.05f, 0.f, true);
            }
            check(memBegin.state == begin,
                  "visible island with unopened inner wall holds BEGIN without jumping to IN");

            // 4) 仅靠转角 >= 255° + 丢外边但无出口走廊支持不能误进 OUT
            bird::RingStateMachine noCorridor;
            noCorridor.state = running;
            noCorridor.accumYawDeg = 262.f;
            noCorridor.update(false, false, false, false, leftRing ? left : empty, leftRing ? empty : right,
                              false, false, true, false, true, false, false, 0.033f, 1.f, true,
                              bird::RingEvidence::Missing, false, /*exitCorridorVisible=*/false);
            check(noCorridor.state == running,
                  "yaw>=255 and missing outer edge without exit corridor cannot alone trigger OUT");

            // 5) 15 / 18 / 30 / 60 FPS 同物理运动（1.2 m/s, 90 deg/s）里程/航向对齐迁移一致性
            std::vector<float> outYawAtFps, endYawAtFps;
            for (float fps : {15.f, 18.f, 30.f, 60.f}) {
                const float dt = 1.f / fps;
                const float degPerSec = 90.f; // 4 s = 360 deg
                bird::RingStateMachine m;
                m.state = in;
                float outYaw = -1.f, endYaw = -1.f;
                const auto sL = straightEdge(204.f), sR = straightEdge(396.f);
                for (int step = 0; step < static_cast<int>(5.0f * fps); ++step) {
                    const float t = step * dt;
                    const float dYaw = degPerSec * dt;
                    const float trueYaw = t * degPerSec;
                    if (m.state == in) {
                        m.update(false, false, false, false, innerArc, outerWall, false, false,
                                 true, false, true, false, false, dt, dYaw, true,
                                 bird::RingEvidence::Strong, true, false);
                    } else if (m.state == running) {
                        const bool exitNow = (trueYaw >= 210.f);
                        m.update(false, false, false, false, innerArc, outerWall, false, false,
                                 true, exitNow, true, false, false, dt, dYaw, true,
                                 bird::RingEvidence::Missing, false, exitNow);
                        if (m.state == out && outYaw < 0.f) outYaw = m.accumYawDeg;
                    } else if (m.state == out) {
                        const bool straightNow = (trueYaw >= 285.f);
                        m.update(false, false, false, false, straightNow ? sL : innerArc,
                                 straightNow ? sR : outerWall, false, false, false, !straightNow, true,
                                 false, false, dt, dYaw, true, bird::RingEvidence::Missing, false, true);
                        if (m.state == end && endYaw < 0.f) endYaw = m.accumYawDeg;
                    } else {
                        break;
                    }
                }
                check(outYaw > 205.f && outYaw < 230.f && endYaw > 280.f && endYaw < 315.f,
                      "FPS-invariant milestones reach OUT and END at consistent physical yaw");
                outYawAtFps.push_back(outYaw);
                endYawAtFps.push_back(endYaw);
            }
            float maxOutSpread = *std::max_element(outYawAtFps.begin(), outYawAtFps.end()) -
                                 *std::min_element(outYawAtFps.begin(), outYawAtFps.end());
            float maxEndSpread = *std::max_element(endYawAtFps.begin(), endYawAtFps.end()) -
                                 *std::min_element(endYawAtFps.begin(), endYawAtFps.end());
            check(maxOutSpread <= 12.f && maxEndSpread <= 15.f,
                  "15/18/30/60 FPS OUT/END transition milestones align closely in physical progress");
        }

        std::cout << "All ring state tests passed. Real ring geometry still needs field validation.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
