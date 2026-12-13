#include "ring_motion.hpp"
#include "ring_state.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

static void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
    std::cout << "PASS: " << msg << '\n';
}

static vision_link::F407Status makeV5(std::uint16_t seq, std::uint32_t uptimeMs,
                                      std::int32_t odomMm, std::int32_t yawMrad,
                                      std::int16_t gyroMradS = 0, std::int16_t speedMmps = 1000,
                                      std::uint8_t mflags = 0x07, std::uint8_t epoch = 1,
                                      std::uint32_t session = 0x11223344u) {
    vision_link::F407Status st{};
    st.seq = seq;
    st.state = vision_link::F407State::Run;
    st.flags = static_cast<std::uint8_t>(vision_link::SessionValid | vision_link::Autonomous);
    st.boundSession = session;
    st.uptimeMs = uptimeMs;
    st.speedMmps = speedMmps;
    st.hasSpeed = true;
    st.lap = 1;
    st.odomMm = odomMm;
    st.hasV3 = true;
    st.hasV4 = true;
    st.yawMrad = yawMrad;
    st.gyroMradS = gyroMradS;
    st.motionFlags = mflags;
    st.motionEpoch = epoch;
    st.hasV5 = true;
    return st;
}

static void test_motion_time_and_sign() {
    using namespace ring_motion;
    // 1) 核心符号与尺度用例：yaw 1500 -> 1300 mrad (左正)，odom 1000 -> 1100 mm
    //    期望：前进 +0.10 m、右转 +0.20 rad，右环进度 +11.46°，左环进度 -11.46°。
    {
        RingMotionBuffer buf;
        const std::int64_t transitUs = (62LL * 10LL * 1000000LL) / 115200LL;
        // 模拟两台设备存在任意大绝对时钟偏移（host 比 board 快 5000 秒），验证绝不直接相减绝对时间。
        const std::int64_t trueOffsetUs = 5000000000LL;
        buf.push(makeV5(1, 1000, 1000, 1500, -2000, 1000), trueOffsetUs + 1000000LL + transitUs);
        buf.push(makeV5(2, 1100, 1100, 1300, -2000, 1000), trueOffsetUs + 1100000LL + transitUs);

        const std::int64_t t0 = trueOffsetUs + 1000000LL;
        const std::int64_t t1 = trueOffsetUs + 1100000LL;
        const auto d = buf.delta(t0, t1);
        check(d.valid && d.hasYawDelta && d.source == MotionSource::V5GyroFused,
              "v5 interpolated delta is valid with V5GyroFused source");
        check(std::abs(d.dsM - 0.10f) < 1e-4f, "odom 1000->1100 mm yields dsM = +0.10 m");
        check(std::abs(d.dYawRightRad - 0.20f) < 1e-4f, "yaw 1500->1300 mrad yields right-turn +0.20 rad");
        const float deg = d.dYawRightRad * 180.f / static_cast<float>(CV_PI);
        check(std::abs((+1.f * deg) - 11.459156f) < 0.02f, "right-ring progress increases by +11.46 deg");
        check(std::abs((-1.f * deg) + 11.459156f) < 0.02f, "left-ring progress changes by -11.46 deg");

        // 2) 重复同一图像时间戳：进度增量为 0。
        const auto dup = buf.delta(t1, t1);
        check(dup.valid && std::abs(dup.dsM) < 1e-6f && std::abs(dup.dYawRightRad) < 1e-6f,
              "duplicate image timestamp adds 0 m and 0 deg");
    }

    // 3) 静止原地转向：有转角可旋转，无位移不平移。
    {
        RingMotionBuffer buf;
        const std::int64_t transitUs = (62LL * 10LL * 1000000LL) / 115200LL;
        buf.push(makeV5(1, 2000, 1000, 0, -5000, 0), 2000000LL + transitUs);
        buf.push(makeV5(2, 2100, 1000, -500, -5000, 0), 2100000LL + transitUs);
        const auto rot = buf.delta(2000000LL, 2100000LL);
        check(rot.valid && std::abs(rot.dsM) < 1e-6f && std::abs(rot.dYawRightRad - 0.50f) < 1e-4f,
              "stationary rotation rotates by +0.50 rad with zero translation");
    }

    // 4) 过期(>100 ms)、外推限幅(<=40 ms)、设备重启、epoch 切换与离群增量保护：禁止瞬间跳到 OUT。
    {
        RingMotionBuffer buf;
        const std::int64_t transitUs = (62LL * 10LL * 1000000LL) / 115200LL;
        buf.push(makeV5(1, 1000, 1000, 0, -1000, 1000), 1000000LL + transitUs);
        buf.push(makeV5(2, 1020, 1020, -20, -1000, 1000), 1020000LL + transitUs);

        // 短时外推 30 ms (<=40 ms)：有效且标记 Extrapolated
        const auto ext = buf.delta(1000000LL, 1050000LL);
        check(ext.valid && ext.source == MotionSource::Extrapolated &&
              std::abs(ext.dsM - 0.05f) < 0.005f && std::abs(ext.dYawRightRad - 0.05f) < 0.005f,
              "<=40 ms extrapolation uses speed and fresh gyro cleanly");

        // 超过 100 ms 无新样本：必须判 Stale，不能靠截断 dt 续命
        const auto stale = buf.delta(1050000LL, 1150000LL);
        check(!stale.valid && stale.source == MotionSource::Stale,
              ">100 ms without new STATUS is rejected as Stale");

        // 注入离群跳变（20 ms 内航向突变 4.0 rad = 229 deg）：必须拒绝，禁止驱动状态机跳 OUT
        buf.push(makeV5(3, 1200, 1200, 0, -1000, 1000), 1200000LL + transitUs);
        buf.push(makeV5(4, 1220, 1220, -4000, -1000, 1000), 1220000LL + transitUs);
        const auto outlier = buf.delta(1200000LL, 1220000LL);
        check(!outlier.valid, "outlier yaw jump (4 rad in 20 ms) is rejected");

        // epoch 变化清空历史，不跨 epoch 误算增量
        buf.push(makeV5(5, 1300, 0, 0, 0, 1000, 0x07, 2), 1300000LL + transitUs);
        const auto afterEpoch = buf.delta(1220000LL, 1300000LL);
        check(!afterEpoch.valid, "motion_epoch change clears buffer and prevents cross-epoch delta");

        // 设备重启（uptime 回退）清空历史
        buf.push(makeV5(6, 1320, 20, -20, -1000, 1000, 0x07, 2), 1320000LL + transitUs);
        buf.push(makeV5(1, 50, 0, 0, 0, 0, 0x07, 0), 1400000LL + transitUs);
        const auto afterReboot = buf.delta(1320000LL, 1400000LL);
        check(!afterReboot.valid, "device reboot clears buffer and prevents false jump");
    }

    // 5) 32 位 uptime 回绕解包 + 轮差降级（无新鲜陀螺，bit0=1 bit1=0）+ v4 兼容模式标记。
    {
        RingMotionBuffer buf;
        const std::int64_t transitUs = (62LL * 10LL * 1000000LL) / 115200LL;
        buf.push(makeV5(1, 0xFFFFFFF0u, 1000, 1000, 0, 1000,
                        static_cast<std::uint8_t>(vision_link::MotionYawValid | vision_link::MotionOdomValid)),
                 10000000LL + transitUs);
        buf.push(makeV5(2, 0x00000018u, 1040, 920, 0, 1000,
                        static_cast<std::uint8_t>(vision_link::MotionYawValid | vision_link::MotionOdomValid)),
                 10040000LL + transitUs);
        const auto wrap = buf.delta(10000000LL, 10040000LL);
        check(wrap.valid && wrap.source == MotionSource::V5WheelDiff && !wrap.gyroFresh &&
              std::abs(wrap.dsM - 0.04f) < 1e-4f && std::abs(wrap.dYawRightRad - 0.08f) < 1e-4f,
              "32-bit uptime wrap unwraps smoothly and marks V5WheelDiff when gyro not fresh");
    }
}

int main() {
    try {
        test_motion_time_and_sign();
        std::cout << "All ring motion tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
