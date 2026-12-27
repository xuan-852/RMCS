// Real executor, synthetic CAN transport. No USB, firmware or hardware required.
#include "executor.hpp"
#include "hardware/device/can_io_board.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <span>

namespace {
using Board = rmcs_core::hardware::device::CanIoBoard;
using Pin = Board::Pin;
using Component = rmcs_executor::Component;

void check(bool ok, const char* reason) {
    if (!ok) {
        std::fprintf(stderr, "CanIoBoard: %s\n", reason);
        std::_Exit(EXIT_FAILURE);
    }
}

class Control final : public Component {
public:
    Control() {
        register_input("/io/ready", ready);
        register_input("/io/online", online);
        register_input("/io/enabled", enabled);
        register_input("/io/needs_rearm", rearm);
        register_input("/io/error_mask", errors);
        register_input("/di", di);
        register_input("/di/valid", di_valid);
        register_input("/adc", adc);
        register_input("/adc/valid", adc_valid);
        register_input("/other/valid", other_valid);
        register_output("/pwm", pwm, 0.);
        register_output("/out", out, false);
    }

    void update() override {
        ++tick;
        *pwm = tick == 24 ? std::numeric_limits<double>::quiet_NaN()
             : tick == 25 ? 2001.
                          : 1500. + tick;
        *out = tick % 2;
        if (tick == 18 || tick == 64)
            check(
                *ready && *enabled && *online && *di && *di_valid && *adc_valid && *adc == 564,
                "initial or recovered feedback");
        if (tick == 51)
            check(*online && *ready && !*di_valid && !*di && *adc_valid, "DI-only timeout");
        if (tick == 59)
            check(
                *online && *di_valid && !*adc_valid && *adc == 0xffff && *other_valid,
                "ADC group timeout");
        if (tick == 118)
            check(
                *online && *ready && !*enabled && *rearm && *di_valid && *adc_valid,
                "expected read-only reconnection");
        if (tick == 142)
            check(*online && *ready && *enabled && !*rearm && !*errors, "manual rearm");
        if (tick == 98)
            check(
                !*online && !*enabled && !*ready && *rearm && *errors && !*di_valid && !*adc_valid,
                "offline or rearm status");
    }

private:
    unsigned tick{};
    InputInterface<bool> ready, online, enabled, rearm, di, di_valid, adc_valid, other_valid;
    InputInterface<std::uint32_t> errors;
    InputInterface<std::uint16_t> adc;
    OutputInterface<double> pwm;
    OutputInterface<bool> out;
};

class Command final : public Component {
public:
    Board* board{};
    unsigned tick{};
    std::int64_t now{};

    void receive(unsigned id, std::array<std::uint8_t, 8> bytes) {
        board->store_status(id, std::as_bytes(std::span(bytes)), now);
    }

    void update() override {
        const auto lo = static_cast<std::uint8_t>(board->session());
        const auto hi = static_cast<std::uint8_t>(board->session() >> 8);
        bool digital_sent = false, pwm_sent = false;
        board->step_tx(now, [&](auto id, std::span<const std::byte> bytes) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(bytes.data());
            if (id == 0x400 && p[2])
                receive(0x409, {std::uint8_t(128 + p[2]), p[1], 255, p[3], 0, 0, p[4], p[5]});
            if (id == 0x401)
                receive(0x409, {p[0], p[1], p[2], p[3], 0, 0, lo, hi});
            if (id == 0x402) {
                digital_sent = true;
                check(
                    p[2] == 0 && p[3] == 64 && (p[5] >> 6) == tick % 2,
                    "stale DO or unbound DO driven");
            }
            if (id == 0x403) {
                pwm_sent = true;
                check(p[6] + 256U * p[7] == 1500 + tick, "stale PWM");
            }
            if (id == 0x400 && !p[2] && (tick == 24 || tick == 25))
                check(p[6] == 0, "invalid PWM mask");
        });
        if (tick >= 18 && tick <= 64) {
            check(digital_sent, "missing DO");
            check(pwm_sent == (tick != 24 && tick != 25), "invalid PWM or missing recovery");
        }
        if (tick >= 95 && tick <= 120)
            check(!digital_sent && !pwm_sent, "output while offline");
        if (tick == 142)
            check(digital_sent && pwm_sent, "missing control after rearm");
        if (tick == 145)
            rclcpp::shutdown();
    }
};

class Status final : public Component {
public:
    Status()
        : command(create_partner_component<Command>("command"))
        , board(*this, *command, "/io") {
        command->board = &board;
        board.request_digital_input(Pin::kPb14, {}, "/di");
        board.request_adc(Pin::kPa5, 20, "/adc");
        board.request_adc(Pin::kPa0, 20, "/other");
        board.request_pwm(Pin::kPa2, {.min_limit = 1000, .max_limit = 2000}, "/pwm");
        board.request_digital_output(Pin::kPa4, {}, "/out");
        board.request_digital_output(Pin::kPb15, {}, "/unbound");
    }

    void update() override {
        const unsigned tick = ++command->tick;
        // Advance simulated time by 11 ms, so each cycle has one control slot.
        command->now = 1'000'000'000LL + tick * 11'000'000LL;
        if (tick < 65 || tick >= 100)
            command->receive(
                0x408, {std::uint8_t(tick >= 100 && tick <= 120 ? 3 : 7), 0, 0, board.active_ver(),
                        std::uint8_t(board.session()), std::uint8_t(board.session() >> 8), 0, 72});
        if (tick <= 20 || tick >= 52)
            command->receive(0x40a, {0, 2, 0, 2, 0, 2, 0, board.active_ver()});
        if (tick <= 30 || tick >= 60)
            command->receive(0x40c, {1, 0, 0, 0, 0, 0, 0x34, 0x02});
        command->receive(0x40c, {0, 0, 1, 0, 0, 0, 0, 0});
        board.update_status(command->now);
        if (tick == 120)
            board.set_arm_enabled(true);
    }

private:
    std::shared_ptr<Command> command;
    Board board;
};

// Direct-API protocol simulator for frame/group semantics that need no Executor.
struct DirectSim {
    std::array<std::byte, 8> frame{};
    Board board;
    std::int64_t now = 1'000'000'000LL;
    int ms = 0;
    bool send_408 = true, send_40a = true, send_40c_g1 = true;
    bool sim_enabled = false;
    int offline_400_count = 0, offline_400_estop_flags = 0, estop_400_count = 0;
    std::int64_t last_408_time{}, last_40a_time{}, last_40c_time{};

    explicit DirectSim(const Board::Config& cfg) : board(cfg) {}

    void feed(std::uint32_t id, std::initializer_list<int> values) {
        std::array<std::byte, 8> bytes{};
        std::size_t i = 0;
        for (const int v : values) {
            if (i < 8)
                bytes[i++] = static_cast<std::byte>(v);
        }
        board.store_status(id, bytes, now);
    }

    void tick(int count_ms) {
        for (int i = 0; i < count_ms; ++i) {
            now += 1'000'000LL;
            ++ms;
            board.update_status(now);
            board.step_tx(now, [this](std::uint32_t id, std::span<const std::byte> d) {
                auto u8 = [&](std::size_t k) { return std::to_integer<int>(d[k]); };
                const int sl = static_cast<int>(board.session() & 0xFFU);
                const int sh = static_cast<int>((board.session() >> 8U) & 0xFFU);
                const auto base = board.base_can_id();
                if (id == base) {
                    const int flags = u8(0), op = u8(2);
                    if (flags & 2)
                        ++estop_400_count;
                    if (!send_408) {
                        ++offline_400_count;
                        if (flags & 2)
                            ++offline_400_estop_flags;
                    }
                    if (op == 0 || op == 1 || op == 6)
                        sim_enabled = (flags & 1) != 0;
                    else if (op == 2)
                        sim_enabled = false;
                    if ((op >= 1 && op <= 3) || op == 6) {
                        const int ack_op = op == 6 ? 0x86 : 0x80 + op;
                        feed(base + 9, {ack_op, u8(1), 255, u8(3), 0, 0, sl, sh});
                    }
                } else if (id == base + 1) {
                    feed(base + 9, {u8(0), u8(1), u8(2), u8(3), 0, 0, sl, sh});
                }
            });
            if (send_408 && ms % 20 == 0) {
                const int s = static_cast<int>(board.session());
                feed(board.base_can_id() + 8,
                     {sim_enabled ? 7 : 3, ms & 255, ms & 255, board.active_ver(), s & 255,
                      (s >> 8) & 255, 0, 72});
                last_408_time = now;
            }
            if (send_40a && ms % 5 == 0) {
                feed(board.base_can_id() + 10,
                     {0, 0, 0, 6, 0, 6, ms & 255, board.active_ver()});
                last_40a_time = now;
            }
            if (send_40c_g1 && ms % 10 == 0) {
                feed(board.base_can_id() + 12,
                     {1, ms & 255, 0x6F, 0, 0xDE, 0, 0x4D, 1});
                last_40c_time = now;
            }
        }
    }
};

void run_protocol_semantics() {
    Board::Config cfg;
    cfg.feedback_timeout_ms = 60;
    DirectSim sim(cfg);
    auto& b = sim.board;

    check(b.request_digital_input(Pin::kPb14, {.period_ms = 5}), "DI1 request failed");
    check(b.request_digital_input(Pin::kPb15, {.period_ms = 200}), "DI2 request failed");
    check(b.request_adc(Pin::kPa3, 10), "ADC3 request failed");
    check(b.request_adc(Pin::kPa4, 200), "ADC4 request failed");

    sim.tick(100);
    sim.tick(50);
    check(b.sync_state() == Board::SyncState::kReady, "protocol sim did not reach READY");
    check((b.digital_inputs().valid & 0x0600U) == 0x0600U, "initial DI valid mask wrong");
    check(b.adc_read(Pin::kPa3) == 111 && b.adc_read(Pin::kPa4) == 222, "initial ADC values wrong");

    // 40A is one shared snapshot at the group's minimum period (5 ms), not per-pin 200 ms.
    sim.send_40a = false;
    sim.tick(50);
    check(sim.now - sim.last_40a_time < 60'000'000LL, "DI freshness test alignment");
    check((b.digital_inputs().valid & 0x0600U) == 0x0600U, "DI expired too early");
    while (sim.now - sim.last_40a_time < 65'000'000LL)
        sim.tick(1);
    check((b.digital_inputs().valid & 0x0600U) == 0, "40A group timeout must expire all DI pins");
    sim.send_40a = true;
    sim.tick(20);
    check((b.digital_inputs().valid & 0x0600U) == 0x0600U, "DI did not recover with 40A");

    // 40C group 1 covers IN3/IN4/IN5 and is transmitted at its minimum nonzero period (10 ms).
    sim.send_40c_g1 = false;
    sim.tick(50);
    check(sim.now - sim.last_40c_time < 60'000'000LL, "ADC freshness test alignment");
    check(b.adc_read(Pin::kPa4) == 222, "ADC expired too early");
    while (sim.now - sim.last_40c_time < 65'000'000LL)
        sim.tick(1);
    check(b.adc_read(Pin::kPa3) == 0xFFFFU && b.adc_read(Pin::kPa4) == 0xFFFFU,
          "40C group timeout must expire all channels in group");
    sim.send_40c_g1 = true;
    sim.tick(20);
    check(b.adc_read(Pin::kPa3) == 111 && b.adc_read(Pin::kPa4) == 222,
          "ADC did not recover with 40C group 1");

    // Local 40B queue overflow raises kEventLost once, and clears after a fresh session.
    for (int j = 0; j < 140; ++j)
        sim.feed(b.base_can_id() + 11, {9, 1, j & 255, b.active_ver(), 0, 0, 0, 0});
    b.update_status(sim.now);
    const auto event_lost_bit = static_cast<std::uint32_t>(Board::ErrorCode::kEventLost);
    check(b.edge_overflows() > 0 && (b.error_mask() & event_lost_bit) != 0,
          "40B queue overflow did not raise kEventLost");
    b.reconfigure();
    sim.tick(300);
    check(b.sync_state() == Board::SyncState::kReady, "board did not recover after reconfigure");
    check((b.error_mask() & event_lost_bit) == 0, "stale local overflow stayed active after session reset");

    // Non-estop offline halt must send a disabled heartbeat (flags=0), not emergency-stop flags.
    sim.send_408 = false;
    sim.tick(340);
    check(sim.offline_400_count > 0 && sim.offline_400_estop_flags == 0,
          "non-estop offline halt asserted emergency-stop flag");
    sim.send_408 = true;
    sim.tick(350);
    check(b.sync_state() == Board::SyncState::kReady, "board did not reconnect after offline halt");

    // Explicit estop must set flags bit1.
    b.set_estop(true);
    sim.tick(15);
    check(sim.estop_400_count > 0, "explicit estop did not send emergency-stop heartbeat flag");

    std::puts("CanIoBoard protocol semantics checks passed.");
}
} // namespace

int main(int argc, char** argv) {
    run_protocol_semantics();
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor ros;
    rmcs_executor::Executor executor("io_test", ros);
    Component::initializing_component_name = "status";
    executor.add_component(std::make_shared<Status>());
    Component::initializing_component_name = "control";
    executor.add_component(std::make_shared<Control>());
    executor.start();
    while (rclcpp::ok())
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
}
