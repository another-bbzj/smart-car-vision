#include "mpc_controller.hpp"
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

constexpr float kMpp = 0.45f / 192.f;
constexpr float kVx = 285.f;
constexpr float kVy = 510.f;

void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
    std::cout << "PASS: " << msg << '\n';
}

// 闭环物理仿真：含 40 ms 一阶执行器滞后的差速小车从直道驶入环岛（直道 -> 半径 R 圆弧）。
// 对比纯跟踪（Pure Pursuit）与 Step 2 LTV-MPC 在入环过渡段的最大内切深度与环内稳态内切。
struct SimMetrics {
    float maxInwardCutM = 0.f;
    float steadyStateAbsLatM = 0.f;
};

// 生成世界系中“先直行 straightLenM 再向左弯半径 radiusM”的路径，并投影到当前车体鸟瞰系（带 20 cm 车底盲区）
struct WorldPose {
    float x = 0.f;   // 世界系 x 向右 (m)
    float y = 0.f;   // 世界系 y 向上 (m)
    float yaw = 0.f; // 世界系航向：0=朝 +y 向上，左转为正 (rad)
};

// 计算世界系路径点 (x(s), y(s), theta(s))：s <= straightLen 沿 +y 直行，s > straightLen 沿左圆弧半径 R
void sampleStraightToRing(float s, float straightLen, float R,
                          float& wx, float& wy, float& theta, float& kappa) {
    if (s <= straightLen) {
        wx = 0.f;
        wy = s;
        theta = 0.f;
        kappa = 0.f;
    } else {
        const float phi = (s - straightLen) / R;
        // 左圆心在 (-R, straightLen)
        wx = -R * (1.f - std::cos(phi));
        wy = straightLen + R * std::sin(phi);
        theta = phi;
        kappa = 1.f / R;
    }
}

// 计算车体当前精确 Frenet 误差 (latLeftPos, hdgLeftPos, sClosest)
void worldToFrenet(const WorldPose& car, float straightLen, float R,
                   float& sClosest, float& latLeftPos, float& hdgLeftPos) {
    if (car.y <= straightLen && car.x > -0.5f * R) {
        sClosest = std::max(0.f, car.y);
        latLeftPos = -car.x; // 世界 x 向右 => car.x < 0 表示车在中线左侧 (+lat)
        hdgLeftPos = car.yaw;
    } else {
        const float dx = car.x - (-R);
        const float dy = car.y - straightLen;
        const float dist = std::hypot(dx, dy);
        float phi = std::atan2(dy, dx); // phi=0 在 (0, straightLen), 逆时针增加
        if (phi < 0.f) phi += 6.2831853f;
        sClosest = straightLen + phi * R;
        // 左环岛：距圆心更近 (dist < R) 为向内切 (+lat)
        latLeftPos = R - dist;
        hdgLeftPos = car.yaw - phi;
        while (hdgLeftPos > 3.14159265f) hdgLeftPos -= 6.2831853f;
        while (hdgLeftPos < -3.14159265f) hdgLeftPos += 6.2831853f;
    }
}

// 将世界系路径投影到车体鸟瞰像素系（模拟 20 cm 车底盲区 + 70 cm 前方可见窗）
std::vector<axle_frenet::Vec2> renderBirdCenterline(const WorldPose& car, float sCar,
                                                    float straightLen, float R,
                                                    float blindM = 0.20f) {
    std::vector<axle_frenet::Vec2> pts;
    const float c = std::cos(car.yaw), s = std::sin(car.yaw);
    // 车体朝向向量 fwd = (-sin(yaw), cos(yaw)), 右向量 right = (cos(yaw), sin(yaw))
    for (int i = 0; i < 65; ++i) {
        const float sp = sCar + blindM + i * (5.f * kMpp);
        float wx, wy, th, kap;
        sampleStraightToRing(sp, straightLen, R, wx, wy, th, kap);
        const float dx = wx - car.x;
        const float dy = wy - car.y;
        const float localRight = dx * c + dy * s;
        const float localFwd = -dx * s + dy * c;
        if (localFwd < 0.05f) continue;
        pts.push_back({kVx + localRight / kMpp, kVy - localFwd / kMpp});
    }
    return pts;
}

SimMetrics runStraightToRingSim(bool useMpc, float R, float speedMps, float lookaheadM = 0.26f) {
    constexpr float straightLen = 0.70f;
    constexpr float simDt = 0.005f;   // 200 Hz 物理 + F407 周期
    constexpr float yawTau = 0.040f;  // 40 ms 真实角速度滞后
    WorldPose car{0.f, 0.05f, 0.f};
    float omegaAct = 0.f;
    float omegaCmd = 0.f;

    mpc::LinearTimeVaryingMpc solver;
    mpc::Config cfg;
    cfg.yawTauSec = yawTau;

    SimMetrics m;
    float steadySum = 0.f;
    int steadyCnt = 0;

    for (int step = 0; step < 500; ++step) { // 2.5 s
        float sCar = 0.f, lat = 0.f, hdg = 0.f;
        worldToFrenet(car, straightLen, R, sCar, lat, hdg);
        if (lat > m.maxInwardCutM) m.maxInwardCutM = lat;
        if (sCar > straightLen + 0.85f * R) {
            steadySum += std::abs(lat);
            ++steadyCnt;
        }

        // 每 4 步 = 50 Hz 视觉更新
        if (step % 4 == 0) {
            const auto center = renderBirdCenterline(car, sCar, straightLen, R, 0.20f);
            if (center.size() < 6) break;
            if (useMpc) {
                const auto pose = axle_frenet::estimatePose(center, kVx, kVy, kMpp);
                const bool inRing = (sCar > straightLen - 0.10f);
                const auto res = solver.solveFromCenterline(center, kVx, kVy, kMpp, pose, speedMps, inRing, cfg);
                if (res.valid) {
                    omegaCmd = res.omegaCmdRadS;
                }
            } else {
                // 经典 Pure Pursuit（单前瞻点 L_d = lookaheadM）
                const float laPx = lookaheadM / kMpp;
                axle_frenet::Vec2 target = center.back();
                for (const auto& pt : center) {
                    const float dist = std::hypot(pt.x - kVx, pt.y - kVy);
                    if (dist >= laPx) { target = pt; break; }
                }
                const float latR = (target.x - kVx) * kMpp;
                const float fwd = (kVy - target.y) * kMpp;
                const float d2 = latR * latR + fwd * fwd;
                const float kRightPos = (d2 > 1e-6f) ? (2.f * latR / d2) : 0.f;
                omegaCmd = speedMps * (-kRightPos);
            }
        }

        // 一阶角速度执行器滞后 + 差速运动学推进
        omegaAct += (simDt / yawTau) * (omegaCmd - omegaAct);
        car.x += -speedMps * std::sin(car.yaw) * simDt;
        car.y += speedMps * std::cos(car.yaw) * simDt;
        car.yaw += omegaAct * simDt;
    }
    m.steadyStateAbsLatM = (steadyCnt > 0) ? (steadySum / static_cast<float>(steadyCnt)) : 99.f;
    return m;
}

} // namespace

int main() {
    try {
        // 1. 恒定圆环零稳态误差检查（左小环 R=0.45 m 与右大环 R=0.90 m）
        {
            mpc::LinearTimeVaryingMpc solver;
            std::array<float, mpc::kHorizon> kLeft{};
            kLeft.fill(1.f / 0.45f);
            const auto res = solver.solveProfile(0.f, 0.f, 1.0f / 0.45f, 1.0f, kLeft, true);
            check(res.valid, "MPC solves cleanly on small left ring");
            check(std::abs(res.omegaCmdRadS - (1.0f / 0.45f)) < 1e-3f,
                  "small left ring exact zero steady-state bias");

            solver.reset();
            std::array<float, mpc::kHorizon> kRight{};
            kRight.fill(-1.f / 0.90f);
            const auto resR = solver.solveProfile(0.f, 0.f, -1.2f / 0.90f, 1.2f, kRight, true);
            check(resR.valid && std::abs(resR.omegaCmdRadS - (-1.2f / 0.90f)) < 1e-3f,
                  "large right ring exact zero steady-state bias");
        }

        // 2. 内岛走廊硬约束检验：左环岛内车已偏内 +4 cm 且车头继续向内岛偏 +0.18 rad，
        //    MPC 必须立刻降低向内角速度并触发走廊保护，把未来预测最大向内侵入压在安全范围内！
        {
            mpc::LinearTimeVaryingMpc solver;
            std::array<float, mpc::kHorizon> kLeft{};
            kLeft.fill(2.0f);
            mpc::Config cfg;
            cfg.ringInnerCorridorM = 0.06f;
            const auto res = solver.solveProfile(+0.04f, +0.18f, 2.0f, 1.0f, kLeft, true, cfg);
            check(res.valid && res.omegaCmdRadS < 1.0f,
                  "inner-island corridor forces strong outward correction");
            check(res.predictedMaxInnerM <= 0.085f,
                  "predicted trajectory respects inner-island safety corridor");
        }

        // 1b. 普通急弯（非环岛）不得套用环岛 3.6 /m 上限：真实曲率 5 /m 的
        //     直角/发卡弯必须允许 MPC 输出 v*κ；环岛状态仍保持 3.6 /m 保护。
        {
            mpc::LinearTimeVaryingMpc solver;
            std::array<float, mpc::kHorizon> kSharp{};
            kSharp.fill(5.0f);
            const float v = 0.8f;
            const auto normal = solver.solveProfile(0.f, 0.f, v * 5.0f, v, kSharp, false);
            check(normal.valid && std::abs(normal.omegaCmdRadS - v * 5.0f) < 0.05f,
                  "ordinary 5 /m corner is not limited by the ring 3.6 /m cap");
            solver.reset();
            const auto ring = solver.solveProfile(0.f, 0.f, v * 5.0f, v, kSharp, true);
            check(ring.valid && std::abs(ring.omegaCmdRadS) <= v * 3.6f + 1e-3f,
                  "ring geometry still keeps the 3.6 /m cap");
        }

        // 3. 直道入小环岛 (R=0.48 m, v=1.0 m/s, 含 40 ms 滞后 + 20 cm 车底盲区) 闭环对比仿真：
        //    Pure Pursuit 存在显著入环切弦，Step 2 LTV-MPC 将最大内切与环内稳态误差双双压至极低！
        {
            const auto ppSim = runStraightToRingSim(false, 0.48f, 1.0f, 0.26f);
            const auto mpcSim = runStraightToRingSim(true, 0.48f, 1.0f, 0.26f);
            std::cout << "[SIM R=0.48m] PurePursuit maxInwardCut=" << ppSim.maxInwardCutM * 100.f
                      << " cm, steadyLat=" << ppSim.steadyStateAbsLatM * 100.f << " cm\n";
            std::cout << "[SIM R=0.48m] Step2 LTV-MPC maxInwardCut=" << mpcSim.maxInwardCutM * 100.f
                      << " cm, steadyLat=" << mpcSim.steadyStateAbsLatM * 100.f << " cm\n";
            check(mpcSim.maxInwardCutM < ppSim.maxInwardCutM * 0.55f,
                  "Step 2 MPC cuts straight-to-ring inward penetration by >45% vs Pure Pursuit");
            check(mpcSim.maxInwardCutM < 0.025f,
                  "Step 2 MPC straight-to-small-ring max inward cut < 2.5 cm");
            check(mpcSim.steadyStateAbsLatM < 0.005f,
                  "Step 2 MPC small-ring steady-state lateral error < 5 mm");
        }

        // 4. 实时性能基准：连续 1000 次 10 步约束 QP 求解
        {
            mpc::LinearTimeVaryingMpc solver;
            std::array<float, mpc::kHorizon> kSeq{0, 0, 0, 1.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
            const auto t0 = std::chrono::steady_clock::now();
            float sink = 0.f;
            for (int i = 0; i < 1000; ++i) {
                const auto r = solver.solveProfile(0.02f, -0.05f, 1.2f, 1.2f, kSeq, true);
                sink += r.omegaCmdRadS;
            }
            const auto t1 = std::chrono::steady_clock::now();
            const double totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
            std::cout << "[BENCH] 1000 MPC solves took " << totalMs << " ms ("
                      << (totalMs / 1000.0) << " ms/solve, sink=" << sink << ")\n";
            check(totalMs < 200.0, "MPC solve time well within 60 fps real-time budget");
        }

        // 5. 第 5 节：实测 <-> 记忆跳过帧（ringEstimated）交接连续性与符号检验 + 倒钩防御检验
        {
            mpc::LinearTimeVaryingMpc solver;
            mpc::Config cfg;
            WorldPose car{0.f, 0.85f, 0.25f};
            const float R = 0.55f, speed = 0.90f;
            float sCar = 0.f, lat = 0.f, hdg = 0.f;
            worldToFrenet(car, 0.70f, R, sCar, lat, hdg);
            const auto c1 = renderBirdCenterline(car, sCar, 0.70f, R, 0.20f);
            const auto p1 = axle_frenet::estimatePose(c1, kVx, kVy, kMpp);
            const auto r1 = solver.solveFromCenterline(c1, kVx, kVy, kMpp, p1, speed, true, cfg, 1.f / 30.f);
            check(r1.valid && r1.curvatureRightPos < -0.8f,
                  "MPC measured left-ring frame outputs strong left curvature");
            // 模拟 1 帧 ringEstimated（MPC 跳过求解，车体继续沿弧推进 33 ms）
            car.x += -speed * std::sin(car.yaw) * (1.f / 30.f);
            car.y += speed * std::cos(car.yaw) * (1.f / 30.f);
            car.yaw += (speed / R) * (1.f / 30.f);
            worldToFrenet(car, 0.70f, R, sCar, lat, hdg);
            const auto c2 = renderBirdCenterline(car, sCar, 0.70f, R, 0.20f);
            const auto p2 = axle_frenet::estimatePose(c2, kVx, kVy, kMpp);
            const auto r2 = solver.solveFromCenterline(c2, kVx, kVy, kMpp, p2, speed, true, cfg, 1.f / 30.f);
            check(r2.valid && r2.curvatureRightPos < -0.8f &&
                  std::abs(r2.curvatureRightPos - r1.curvatureRightPos) < 0.65f,
                  "MPC resumes smoothly after a skipped ringEstimated frame without sign flip or jump");
        }

        std::cout << "ALL Step 2 LTV-MPC tests & closed-loop simulations PASSED!\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
