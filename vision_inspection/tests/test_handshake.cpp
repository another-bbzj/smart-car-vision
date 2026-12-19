#include "vision_serial.hpp"
#include <iostream>
#include <stdexcept>

// 断言失败立即退出，避免把错误状态迁移当成可用结果。
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 构造一份 F407 STATUS 快照，只填与本测试相关的字段。
vision_link::F407Status makeStatus(std::uint16_t seq, vision_link::F407State state,
                                   std::uint8_t flags, vision_link::Reject reject,
                                   std::uint32_t boundSession, std::uint16_t obsAgeMs,
                                   std::uint32_t uptimeMs, std::uint32_t rejected = 0) {
    vision_link::F407Status s;
    s.seq = seq; s.state = state; s.flags = flags; s.reject = reject;
    s.boundSession = boundSession; s.obsAgeMs = obsAgeMs; s.uptimeMs = uptimeMs; s.rejected = rejected;
    return s;
}

// 每次需要新会话时产生一个确定但不同于当前/对端的值。
constexpr std::uint32_t kFresh = 0xabcd0001u;
std::uint32_t nextSession(std::uint32_t current, std::uint32_t peer) {
    std::uint32_t candidate = current + 1u;
    while (candidate == 0u || candidate == peer) ++candidate;
    return candidate;
}

int main() {
    try {
        using namespace vision_link;
        const auto allowStop = static_cast<std::uint8_t>(AllowHello | SessionValid);
        const auto runNoAllow = static_cast<std::uint8_t>(Autonomous);

        // 场景 1：F407 在 RUN 且不允许 HELLO —— 绝不能自动发 HELLO。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Run, runNoAllow, Reject::None, 0, kNoObservation, 100),
                      100, nextSession);
            check(!h.online(100 + kLinkTimeoutMs), "without STATUS the link is offline, never assumed alive");
            check(!h.helloDue(100) && !h.helloDue(100 + 5000),
                  "RUN with allow_hello=0 never triggers an automatic HELLO");
            check(!h.canTrack(), "unbound session never publishes TYPE=1");
            check(std::string(h.phase(110)) == "WAIT_ALLOW", "phase is WAIT_ALLOW while hello is denied");
            check(h.session() == kFresh, "session is unchanged when HELLO is not allowed");
        }

        // 场景 2/3：STOP 未绑定 —— 首次即发，之后每 300 ms 重试，绑定后停止。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100, 0), 100, nextSession);
            check(h.helloDue(100), "unbound STOP with allow_hello immediately allows a HELLO");
            check(h.session() != kFresh, "entering REBIND generates a new nonzero session");
            check(h.session() != 0, "replacement session is nonzero");
            const auto rebound = h.session();
            h.helloAttempted(100);
            check(!h.helloDue(399), "HELLO is not repeated before 300 ms");
            check(h.helloDue(400), "HELLO retries after 300 ms while still unbound");
            check(h.session() == rebound, "retries inside one REBIND reuse the same session");
            // 对端绑定成功后必须停止 HELLO 并允许发 TYPE=1。
            h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::None, rebound, 30, 200, 0), 500, nextSession);
            check(h.canTrack(), "matching bound_session enables TYPE=1");
            check(!h.helloDue(2000), "HELLO stops once bound");
            check(std::string(h.phase(510)) == "BOUND", "phase becomes BOUND after binding");
        }

        // 场景 4：F407 复位（uptime 回退）—— 换新会话重绑。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100, 0), 100, nextSession);
            const auto first = h.session();
            h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::None, first, 20, 1000, 0), 200, nextSession);
            check(h.canTrack(), "bound before the simulated F407 reset");
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 10, 0), 300, nextSession);
            check(h.session() != first, "uptime rollback is treated as a reset and forces a new session");
            check(!h.canTrack(), "TYPE=1 is suspended until the new session is bound");
            check(h.helloDue(300), "HELLO is due again after a detected reset");
        }

        // 场景 5：完赛关会话（session_valid=0）后自动重绑。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100), 100, nextSession);
            const auto first = h.session();
            h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::None, first, 20, 200), 200, nextSession);
            const auto before = h.session();
            h.observe(makeStatus(3, F407State::Stop, AllowHello, Reject::None, 0, kNoObservation, 300), 300, nextSession);
            check(h.session() != before, "closing the session (session_valid=0) triggers a rebind");
            check(h.helloDue(300), "rebind after session close schedules a HELLO");
        }

        // 场景 6：reject=3 / reject=5 说明对端不认当前会话 —— 重新生成会话。
        for (const auto reject : {Reject::SessionMismatch, Reject::Sequence}) {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100), 100, nextSession);
            const auto bound = h.session();
            h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::None, bound, 20, 200), 200, nextSession);
            check(h.canTrack(), "bound before reject");
            h.observe(makeStatus(3, F407State::Stop, allowStop, reject, bound, 20, 300, 5), 300, nextSession);
            check(h.session() != bound, "reject=3/5 regenerates the session");
        }

        // 场景 7：reject=4 或 obs_age>160 —— 进入 LOW_LATENCY。
        {
            for (const auto& [reject, age] : {std::pair{Reject::Age, static_cast<std::uint16_t>(40)},
                                          std::pair{Reject::None, static_cast<std::uint16_t>(190)}}) {
                Handshake h(kFresh);
                h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100), 100, nextSession);
                const auto bound = h.session();
                h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::None, bound, 20, 200), 200, nextSession);
                h.observe(makeStatus(3, F407State::Stop, allowStop, reject, bound, age, 300, 5), 300, nextSession);
                check(h.canTrack() && h.lowLatency(), "age rejection or stale observation enters LOW_LATENCY");
                check(std::string(h.phase(310)) == "LOW_LATENCY", "phase reports LOW_LATENCY");
                // 恢复新鲜观测后应退出降级。
                h.observe(makeStatus(4, F407State::Stop, allowStop, Reject::None, bound, 20, 400, 5), 400, nextSession);
                check(!h.lowLatency(), "a fresh observation leaves LOW_LATENCY");
                // 没有观测样本（0xFFFF）不能当作"已恢复"的证据。
                h.observe(makeStatus(5, F407State::Stop, allowStop, Reject::None, bound, 190, 500, 5), 500, nextSession);
                check(h.lowLatency(), "stale observation re-enters LOW_LATENCY");
                h.observe(makeStatus(6, F407State::Stop, allowStop, Reject::None, bound, kNoObservation, 600, 5), 600, nextSession);
                check(h.lowLatency(), "an absent observation sample does not clear LOW_LATENCY");
            }
        }

        // 场景 9：1000 ms 无合法 STATUS —— 离线只停 HELLO，已绑定的 TYPE=1 必须继续。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100), 100, nextSession);
            const auto bound = h.session();
            h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::None, bound, 20, 200), 200, nextSession);
            check(h.canTrack(), "bound before the STATUS stream stops");
            check(std::string(h.phase(200 + kStatusOfflineMs)) == "OFFLINE", "STATUS gap beyond 1000 ms becomes OFFLINE");
            check(h.canTrack(), "OFFLINE keeps publishing TYPE=1 on the already bound session");
            check(!h.helloDue(200 + 5000), "OFFLINE never sends HELLO");
            // STATUS 恢复且对端仍认同一会话：保持 BOUND，不发 HELLO。
            h.observe(makeStatus(5, F407State::Stop, SessionValid, Reject::None, bound, 20, 900), 200 + 1200, nextSession);
            check(h.canTrack() && !h.helloDue(200 + 1200), "resuming with a matching session keeps BOUND without HELLO");
        }

        // 未绑定期间误发业务帧会被对端以 reject=3 拒绝：
        // 这不能反过来触发"再换一次会话"，否则会陷入无限重绑。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100, 0), 100, nextSession);
            const auto pending = h.session();
            h.helloAttempted(100);
            check(!maySendBusiness(h), "business frames are blocked while the rebind is pending");
            h.observe(makeStatus(2, F407State::Stop, allowStop, Reject::SessionMismatch, 0, kNoObservation, 200, 3),
                      200, nextSession);
            check(h.session() == pending,
                  "reject=3 while a rebind is pending does not start a second rebind");
            check(h.helloDue(400), "the pending rebind keeps retrying the same session");
        }

        // 协议错误（reject=6/7/8）必须停止刷帧，不能无限重试。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::Field, 0, kNoObservation, 100, 1), 100, nextSession);
            check(!h.helloDue(100) && !h.canTrack(), "protocol field error stops HELLO and TYPE=1");
            check(std::string(h.phase(110)) == "PROTOCOL_ERROR", "phase reports PROTOCOL_ERROR");
        }

        // 没有 STATUS 时不得自发 HELLO；只有显式 legacy 兜底才允许发送。
        {
            Handshake h(kFresh);
            check(!h.helloDue(0) && !h.canTrack(), "no STATUS means no automatic HELLO and no TYPE=1");
            check(h.enableLegacy(1000), "explicit legacy fallback is accepted once");
            check(h.canTrack() && h.legacy(), "legacy fallback allows TYPE=1 as an explicit operator decision");
            check(!h.enableLegacy(2000), "legacy fallback cannot be re-enabled silently");
            check(!h.online(2000), "legacy mode never pretends the STATUS link is alive");
        }

        // 场景 10：重复包、轻微乱序旧包与 seq/uptime32 回绕验证。
        {
            Handshake h(kFresh);
            h.observe(makeStatus(1, F407State::Stop, allowStop, Reject::None, 0, kNoObservation, 100), 100, nextSession);
            const auto bound = h.session();
            h.observe(makeStatus(0xFFFE, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 1000), 200, nextSession);
            check(h.canTrack(), "bound in RUN before seq wrap");
            // 重复完全相同的包：不刷新，也不触发重绑
            h.observe(makeStatus(0xFFFE, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 1000), 220, nextSession);
            check(h.canTrack() && h.session() == bound, "duplicate STATUS does not break binding");
            // 轻微乱序旧包（uptime 回退 20 ms，seq 更旧）：忽略而非误判设备复位
            h.observe(makeStatus(0xFFFD, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 980), 230, nextSession);
            check(h.canTrack() && h.session() == bound && h.status()->uptimeMs == 1000,
                  "minor out-of-order STATUS ignored without false reboot");
            check(h.statusAgeMs(370) == 170, "duplicate and out-of-order status cannot revive a task request");
            // seq 正常 0xFFFF -> 0x0000 回绕
            h.observe(makeStatus(0xFFFF, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 1020), 240, nextSession);
            h.observe(makeStatus(0x0000, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 1040), 260, nextSession);
            check(h.canTrack() && h.status()->seq == 0, "seq 0xFFFF->0 wrap maintains binding");
            // 32 位 uptime 自然回绕（0xFFFFFFF0 -> 0x00000010）：不得误判为复位
            h.observe(makeStatus(1, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 0xFFFFFFF0u), 300, nextSession);
            h.observe(makeStatus(2, F407State::Run, static_cast<std::uint8_t>(SessionValid | Autonomous),
                                 Reject::None, bound, 20, 0x00000010u), 320, nextSession);
            check(h.canTrack() && h.session() == bound, "32-bit uptime wrap is not mistaken for reboot");
        }

        std::cout << "All handshake tests passed. Real F407 timing and wiring remain untested.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
