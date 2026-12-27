// Real executor, synthetic CAN transport. No USB, firmware or hardware required.
#include "executor.hpp"
#include "hardware/device/can_io_board.hpp"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <limits>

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
} // namespace

int main(int argc, char** argv) {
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
