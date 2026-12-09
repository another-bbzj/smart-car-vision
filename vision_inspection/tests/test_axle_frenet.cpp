#include "axle_frenet.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

constexpr float kMpp = 0.45f / 192.f; // 0.00234375 m/px
constexpr float kVx = 285.f;
constexpr float kVy = 510.f;

void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
    std::cout << "PASS: " << msg << '\n';
}

// 生成带车底盲区（前方 blindM 起见）的圆弧中线：
//   turnSign = -1 (左转, 圆心在左), +1 (右转, 圆心在右)
//   latErrM  = 车相对圆弧的真实横向偏差（左正）：左环岛内切 >0，外偏 <0；右环岛内切 <0，外偏 >0
//   hdgErr   = 车头相对真实切向的航向误差（逆时针左偏为正，rad）
std::vector<axle_frenet::Vec2> makeRingArc(float radiusM, float turnSign,
                                           float latErrM, float hdgErrRad,
                                           float blindM = 0.22f, int count = 24) {
    const float Rpx = radiusM / kMpp;
    // 在路径切向坐标系中：切向朝上 (0,-1)，圆心在 (turnSign*R, 0)
    // 车在切向坐标系中横向坐标 x_car = -latErrM（左为负），车头顺时针转 -hdgErrRad
    // 转到车体坐标系（车在原点，车头朝 -y）：把路径点先平移 (-x_car, 0) 再顺时针旋转 +hdgErrRad
    const float c = std::cos(hdgErrRad);
    const float s = std::sin(hdgErrRad);
    const float cxRoad = turnSign * Rpx;
    const float xCarRoad = -latErrM / kMpp;

    std::vector<axle_frenet::Vec2> pts;
    pts.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        const float arcM = blindM + static_cast<float>(i) * (5.f * kMpp);
        const float phi = arcM / radiusM;
        const float pxRoad = cxRoad - turnSign * Rpx * std::cos(phi);
        const float pyRoad = -Rpx * std::sin(phi);
        const float dx = pxRoad - xCarRoad;
        const float dy = pyRoad;
        // 车体逆时针偏 hdgErrRad => 世界点在车体系顺时针转 hdgErrRad
        // 屏幕系(x右, y下)：顺时针旋转 +theta 为 x' = x*cos - y*sin, y' = x*sin + y*cos
        const float bx = kVx + dx * c - dy * s;
        const float by = kVy + dx * s + dy * c;
        pts.push_back({bx, by});
    }
    return pts;
}

} // namespace

int main() {
    try {
        // 1. 小左环岛 R=0.50m，车 100% 精准压线 (lat=0, hdg=0)，存在 22 cm 车底盲区：
        //    旧方法会报 heading ≈ -0.48 rad (-27.5°)，Step 1 后轴反推必须 < 0.002 rad & < 1 mm！
        {
            const auto arc = makeRingArc(0.50f, -1.f, 0.0f, 0.0f, 0.22f);
            const auto pose = axle_frenet::estimatePose(arc, kVx, kVy, kMpp);
            check(pose.valid && pose.circleFit, "small left ring fits circle cleanly");
            check(std::abs(pose.lateralMeters) < 0.002f, "small left ring zero blind-zone lateral bias");
            check(std::abs(pose.headingRad) < 0.003f, "small left ring zero blind-zone heading bias");
            check(std::abs(pose.curvatureInvM - (-2.0f)) < 0.02f, "small left ring exact curvature -2.0/m");
        }

        // 2. 大右环岛 R=0.95m，车内切 6 cm (右环岛内切=车在右侧 => lat=-0.06 m)，车头左偏 +0.12 rad
        {
            const auto arc = makeRingArc(0.95f, +1.f, -0.06f, +0.12f, 0.20f);
            const auto pose = axle_frenet::estimatePose(arc, kVx, kVy, kMpp);
            check(pose.valid && pose.circleFit, "large right ring fits circle cleanly");
            check(std::abs(pose.lateralMeters - (-0.06f)) < 0.003f, "large right ring exact lateral -6cm");
            check(std::abs(pose.headingRad - 0.12f) < 0.005f, "large right ring exact heading +0.12rad");
            check(std::abs(pose.curvatureInvM - (1.f / 0.95f)) < 0.02f, "large right ring exact curvature +1.05/m");
        }

        // 3. 左环岛内切 5 cm (lat=+0.05 m)，车头右偏 -0.10 rad
        {
            const auto arc = makeRingArc(0.55f, -1.f, +0.05f, -0.10f, 0.22f);
            const auto pose = axle_frenet::estimatePose(arc, kVx, kVy, kMpp);
            check(pose.valid && pose.circleFit, "left ring with pose error fits circle");
            check(std::abs(pose.lateralMeters - 0.05f) < 0.003f, "left ring exact lateral +5cm");
            check(std::abs(pose.headingRad - (-0.10f)) < 0.005f, "left ring exact heading -0.10rad");
        }

        // 4. 直道带 22 cm 盲区，车左偏 +4 cm，车头左偏 +8° (+0.1396 rad)：反推到后轴必须精确无盲区偏移
        {
            const float latM = 0.04f;
            const float hdg = 0.13962634f;
            const float c = std::cos(hdg), s = std::sin(hdg);
            std::vector<axle_frenet::Vec2> line;
            for (int i = 0; i < 20; ++i) {
                const float dy = -(0.22f / kMpp + i * 5.f);
                const float dx = +latM / kMpp; // 中线在车右 +4 cm => 车在左 +4 cm
                line.push_back({kVx + dx * c - dy * s, kVy + dx * s + dy * c});
            }
            const auto pose = axle_frenet::estimatePose(line, kVx, kVy, kMpp);
            check(pose.valid && !pose.circleFit, "straight road uses line-to-axle projection");
            check(std::abs(pose.lateralMeters - latM) < 0.002f, "straight road zero blind-zone lateral bias");
            check(std::abs(pose.headingRad - hdg) < 0.003f, "straight road exact heading");
            check(std::abs(pose.curvatureInvM) < 0.01f, "straight road curvature is zero");
        }

        // 5. 带 ±1.5 px 抖动噪点的直道：圆弧 vs 直线模型选择必须稳定拒绝伪圆，曲率归零
        {
            std::vector<axle_frenet::Vec2> noisyLine;
            for (int i = 0; i < 36; ++i) {
                const float jitter = 1.4f * std::sin(static_cast<float>(i) * 0.65f);
                noisyLine.push_back({kVx + jitter, kVy - 70.f - i * 5.f});
            }
            const auto pose = axle_frenet::estimatePose(noisyLine, kVx, kVy, kMpp);
            check(pose.valid && !pose.circleFit, "noisy straight rejects false circle fit");
            check(std::abs(pose.curvatureInvM) < 0.01f, "noisy straight keeps zero curvature");
        }

        // 6. 中弯 R=1.20m（k=+0.833/m）带 ±1.2 px 边缘噪声：36 点窗口必须稳定拟合出真实曲率而非归零
        {
            auto arc = makeRingArc(1.20f, +1.f, 0.0f, 0.0f, 0.18f, 36);
            for (std::size_t i = 0; i < arc.size(); ++i) {
                arc[i].x += 1.2f * std::sin(static_cast<float>(i) * 0.5f);
            }
            const auto pose = axle_frenet::estimatePose(arc, kVx, kVy, kMpp);
            check(pose.valid && pose.circleFit, "noisy medium bend R=1.2m fits circle via 36-pt window");
            check(std::abs(pose.curvatureInvM - (1.f / 1.20f)) < 0.12f, "noisy medium bend keeps accurate curvature");
        }

        // 7. 直入弯过渡（前 10 cm 直道接 R=0.50m 右弯）：36 点窗口能提前感知入弯曲率而非返回 0
        {
            std::vector<axle_frenet::Vec2> entry;
            const float Rpx = 0.50f / kMpp;
            const float blindPx = 70.f;
            const float straightPx = 42.f; // 10 cm
            for (int i = 0; i < 36; ++i) {
                const float s = i * 5.f;
                if (s <= straightPx) {
                    entry.push_back({kVx, kVy - blindPx - s});
                } else {
                    const float phi = (s - straightPx) / Rpx;
                    entry.push_back({kVx + Rpx * (1.f - std::cos(phi)),
                                     kVy - blindPx - straightPx - Rpx * std::sin(phi)});
                }
            }
            const auto pose = axle_frenet::estimatePose(entry, kVx, kVy, kMpp);
            check(pose.valid && pose.circleFit && pose.curvatureInvM > 1.0f,
                  "straight-to-bend entry captures bend curvature early");
        }

        std::cout << "ALL Step 1 axle_frenet tests PASSED!\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
