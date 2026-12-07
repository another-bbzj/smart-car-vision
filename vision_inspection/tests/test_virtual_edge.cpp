#include "virtual_edge.hpp"
#include "img_handle.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

static void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
    std::cout << "PASS: " << msg << '\n';
}

template <typename InsideFn>
static cv::Mat renderCameraFromBird(InsideFn isRoadBird) {
    cv::Mat img(bird::kInputHeight, bird::kInputWidth, CV_8UC3, cv::Scalar(180, 50, 20));
    for (int y = 0; y < bird::kInputHeight; ++y) {
        auto* row = img.ptr<cv::Vec3b>(y);
        for (int x = 0; x < bird::kInputWidth; ++x) {
            const float bx = UndistInverseMapW[y][x];
            const float by = UndistInverseMapH[y][x];
            if (std::isfinite(bx) && std::isfinite(by) && isRoadBird(bx, by)) {
                row[x] = cv::Vec3b(225, 225, 225);
            }
        }
    }
    return img;
}

int main() {
    try {
        const cv::Point2f vp(285.f, 510.f);
        const auto t0 = std::chrono::steady_clock::now();

        // 1. SE(2) 刚体旋转+前向推进符号验证：车向右转 +0.1 rad 并前进 10 px，正前方点应向车体左侧偏移且更近。
        {
            const cv::Point2f ahead(285.f, 410.f);
            const cv::Point2f moved = virtual_edge::propagatePointSE2(ahead, vp, 10.f, +0.10f);
            check(moved.x < ahead.x - 9.f && moved.y > ahead.y + 9.f,
                  "SE(2) right-turn + forward motion moves world point left and closer to vehicle");
        }

        // 2. A1 孔径问题 + 2-DoF 距离加权横向重锚：速度标度偏差 ±20% 且带 120° 远端噪点时，横向误差收敛 < 2 cm (<8.5 px)。
        {
            std::vector<cv::Point2f> vL, realL;
            for (int i = 0; i < 30; ++i) {
                const float y = 470.f - i * 10.f;
                vL.emplace_back(195.f, y); // 初始横向偏移 +5 px（约 1.17 cm）
                const float farNoise = (i > 22) ? ((i % 2 == 0) ? 8.f : -8.f) : 0.f;
                realL.emplace_back(190.f + farNoise, y);
            }
            float dx = 0.f, dth = 0.f, lastRes = 999.f;
            for (int step = 0; step < 12; ++step) {
                lastRes = virtual_edge::reanchorLateral2DoF(vL, realL, vp, dx, dth);
            }
            float errNear = std::abs(vL.front().x - 190.f);
            check(lastRes >= 0.f && errNear < 2.0f && std::abs(dth) < 0.015f,
                  "A1 2-DoF distance-weighted re-anchoring converges lateral error < 2 px and rejects far 120-deg noise");
        }

        // 3. 安全撤销门禁（防错误提交锁死）：单帧蓝区碰撞不致死，连续 2 帧穿蓝区立即安全释放！
        {
            virtual_edge::VirtualTrack vt;
            std::vector<cv::Point2f> c;
            for (int i = 0; i < 25; ++i) c.emplace_back(285.f, 470.f - i * 10.f);
            vt.observeMeasured(virtual_edge::Kind::Cross, 0, {}, {}, c, {190, 220}, {380, 220}, 0.f, t0, 1);
            cv::Mat allBlueMask = cv::Mat::zeros(480, 640, CV_8UC1);
            const bool frame1 = vt.stepCoast(virtual_edge::Kind::Cross, 0, vp, 0.8f, 0.033f,
                                             400.f, 0.5f, false, allBlueMask, {}, 96.f, nullptr, nullptr,
                                             t0 + std::chrono::milliseconds(33));
            const bool frame2 = vt.stepCoast(virtual_edge::Kind::Cross, 0, vp, 0.8f, 0.033f,
                                             400.f, 0.5f, false, allBlueMask, {}, 96.f, nullptr, nullptr,
                                             t0 + std::chrono::milliseconds(66));
            check(frame1 && !frame2 && vt.phase() == virtual_edge::Phase::Released,
                  "safety gate tolerates 1-frame dropout but immediately releases on 2-frame blue penetration");
        }

        // 4. A2 十字路口 6 帧远端反光遮挡（200 ms）：虚拟十字边线按真实车速 SE(2) 持续桥接且不退化丢线。
        {
            ProcessOptions opt;
            opt.mode = TrackMode::Hsv;
            opt.renderDiagnostics = false;
            opt.curvature = {true, true, true};
            opt.singleEdgeTrusted = true;
            opt.vehiclePoint = vp;
            opt.lookaheadPx = 108.f;
            opt.ringSpeedMps = 0.80f;
            opt.frameDtSec = 0.033f;

            // 真实尺寸 45 cm 十字路口（192 px 宽）
            auto crossImg = renderCameraFromBird([](float bx, float by) {
                const bool mainRoad = (bx >= 189.f && bx <= 381.f);
                const bool sideArm = (by >= 190.f && by <= 382.f);
                return mainRoad || sideArm;
            });
            // 模拟远端出口强反光/被遮挡（画面顶部 y<130 失去远端白色出口，只剩近端主道+十字横臂）
            cv::Mat occludedCross = crossImg.clone();
            occludedCross(cv::Rect(0, 0, 640, 130)).setTo(cv::Scalar(180, 50, 20));

            resetVisionState();
            FrameResult r1;
            for (int i = 0; i < 3; ++i) r1 = img_handle(crossImg, false, opt);
            check(r1.cross != bird::CrossState::None && r1.crossFilled && r1.pursuit.valid,
                  "crossroad establishes measured far bridge before occlusion");

            int trackedCount = 0;
            for (int i = 0; i < 6; ++i) {
                const auto rOcc = img_handle(occludedCross, false, opt);
                if (rOcc.virtualEdge.phase == virtual_edge::Phase::Tracking &&
                    rOcc.virtualEdge.kind == virtual_edge::Kind::Cross &&
                    rOcc.pursuit.valid && std::abs(rOcc.pursuit.curvature) < 0.8f) {
                    ++trackedCount;
                }
            }
            check(trackedCount >= 4,
                  "A2 crossroad virtual edge sustains smooth straight tracking through multi-frame far-exit occlusion");
        }

        // 5. 黄障贝塞尔提交持久化（--yellow-bezier-steer）：黄障滚出画面底部后，虚拟贝塞尔轨继续平滑绕障。
        {
            ProcessOptions opt;
            opt.mode = TrackMode::Hsv;
            opt.enableObstacle = true;
            opt.yellowBezierSteer = true;
            opt.renderDiagnostics = false;
            opt.curvature = {true, true, true};
            opt.vehiclePoint = vp;
            opt.lookaheadPx = 108.f;
            opt.ringSpeedMps = 0.75f;
            opt.frameDtSec = 0.033f;

            cv::Mat withYellow(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::rectangle(withYellow, cv::Rect(170, 0, 300, 480), cv::Scalar(225, 225, 225), cv::FILLED);
            cv::Mat plainRoad = withYellow.clone();
            cv::circle(withYellow, {320, 220}, 24, cv::Scalar(0, 220, 220), cv::FILLED);

            resetVisionState();
            FrameResult ry;
            for (int i = 0; i < 4; ++i) ry = img_handle(withYellow, false, opt);
            check(ry.yellowBypass.valid && ry.selectedSide == std::string("YELLOW_BEZIER_LEFT"),
                  "yellow Bezier bypass commits while yellow disc is visible");

            int persistedFrames = 0;
            for (int i = 0; i < 6; ++i) {
                const auto rc = img_handle(plainRoad, false, opt);
                if (rc.virtualEdge.phase == virtual_edge::Phase::Tracking &&
                    rc.virtualEdge.kind == virtual_edge::Kind::YellowBypass &&
                    rc.pursuit.valid) {
                    ++persistedFrames;
                }
            }
            check(persistedFrames >= 5,
                  "committed yellow Bezier virtual track persists via SE(2) after yellow disc leaves bottom of FOV");
        }

        std::cout << "All virtual_edge tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
