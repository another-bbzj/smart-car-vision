#pragma once
#include <cmath>
#include <cstdint>

namespace vision_link {

// 发送门禁的结果。ageMs 只在 send=true 时可用，过期值不会被压成 200ms。
struct Freshness {
    bool send = false;
    std::uint16_t ageMs = 0;
};

// 用从 capture.read 开始到发送前的本地耗时作保守门禁。
// 这包含读取等待，但无法测量驱动在读取前已积压多久，不能当曝光时间戳。
// 上限采用接收协议的 200ms；低速控制所需的更严格期限仍须单独验证。
inline Freshness checkFreshness(double elapsedMs) {
    if (!std::isfinite(elapsedMs) || elapsedMs < 0 || elapsedMs > 200.0) return {};
    return {true, static_cast<std::uint16_t>(std::ceil(elapsedMs))};
}

} // namespace vision_link
