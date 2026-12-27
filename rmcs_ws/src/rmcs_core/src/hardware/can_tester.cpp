#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fcntl.h>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unistd.h>
#include <utility>

#include <librmcs/board/c_board.hpp>
#include <librmcs/data/datas.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "hardware/device/can_io_board.hpp"

namespace rmcs_core::hardware {

// ═════════════════════════════════════════════════════════════════════════════
// CanTester (CanIoBoard V2.0 · C6T6 独立联调测试组件)
//
//   profile 参数：
//     - terminal : PB14 + PA5 监测，终端按需启用 PA4 或单路舵机
//     - minimal_di : 最短联调流程（仅配置 Pin 9 / PB14 上拉、取反、双边沿、3ms 消抖、10ms 周期）
//     - pwm_demo   : 空载 PWM 示例（TIM2 50Hz + PA0 占空比 0x8000 / 50%）
//     - dart_io    : 镖架 5 路微动 (Pin 9..13) + TIM2 50Hz + PA0 微秒 PWM (500..2500 us)
// ═════════════════════════════════════════════════════════════════════════════
class CanTester
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    using IoBoard = device::CanIoBoard;

    CanTester()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , logger_(get_logger()) {
        initialize();
    }

    CanTester(const CanTester&) = delete;
    CanTester& operator=(const CanTester&) = delete;
    CanTester(CanTester&&) = delete;
    CanTester& operator=(CanTester&&) = delete;

    ~CanTester() override {
        if (tty_ >= 0)
            ::close(tty_);
    }

    void initialize() {
        const auto board_serial = has_parameter("board_serial")
                                    ? get_parameter("board_serial").as_string()
                                    : std::string{};
        const auto can_bus_str =
            has_parameter("can_bus") ? get_parameter("can_bus").as_string() : std::string{"can1"};
        const bool use_can1 = (can_bus_str == "can1" || can_bus_str == "CAN1");

        profile_ = has_parameter("profile") ? get_parameter("profile").as_string()
                                            : std::string{"minimal_di"};
        report_period_ticks_ = static_cast<std::uint64_t>(
            std::max<std::int64_t>(1, read_int("report_period_ticks", 1000)));

        IoBoard::Config cfg;
        cfg.node_id =
            static_cast<std::uint8_t>(std::clamp<std::int64_t>(read_int("node_id", 0), 0, 15));
        cfg.initial_session =
            static_cast<std::uint16_t>(std::clamp<std::int64_t>(read_int("session", 0), 0, 65535));
        cfg.heartbeat_period_ms = static_cast<std::uint32_t>(
            std::max<std::int64_t>(5, read_int("heartbeat_period_ms", 10)));
        cfg.control_period_ms = static_cast<std::uint32_t>(
            std::max<std::int64_t>(5, read_int("control_period_ms", 10)));
        cfg.ack_timeout_ms =
            static_cast<std::uint32_t>(std::max<std::int64_t>(10, read_int("ack_timeout_ms", 50)));
        cfg.online_timeout_ms = static_cast<std::uint32_t>(
            std::max<std::int64_t>(50, read_int("online_timeout_ms", 300)));
        cfg.feedback_timeout_ms = static_cast<std::uint32_t>(
            std::clamp<std::int64_t>(read_int("feedback_timeout_ms", 300), 1, 60000));
        cfg.arm_after_commit = read_bool("arm_after_commit", true);

        tx_enable_.store(read_bool("tx_enable", true), std::memory_order_relaxed);
        const std::uint16_t default_pwm = (profile_ == "pwm_demo") ? std::uint16_t{0x8000}
                                        : (profile_ == "dart_io")  ? std::uint16_t{2060}
                                                                   : std::uint16_t{0};
        default_pwm_ = default_pwm;
        const auto initial = read_int("pwm_value", -1);
        if (!valid_pwm(initial))
            throw std::invalid_argument("Invalid pwm_value for " + profile_);
        pwm_value_.store(initial == -1 ? default_pwm_ : initial);
        for (const char* name : {"pause_once", "pause_pwm_once", "reconfigure", "rearm", "estop"})
            if (!has_parameter(name))
                declare_parameter<bool>(name, false);
        estop_.store(read_bool("estop", false));
        trace_tx_ = read_bool("trace_tx", false);

        auto command = create_partner_component<Command>(get_component_name() + "_command", *this);
        io_board_ = std::make_unique<IoBoard>(*this, *command, "/can_tester/io", cfg);
        if (profile_ == "terminal") {
            register_output("/can_tester/target", target_, Target{});
            io_board_->register_digital_output_input(Pin::kPa4, "/can_tester/pa4");
            io_board_->register_pwm_input(Pin::kPa2, "/can_tester/pa2_us");
            create_partner_component<TerminalControl>(get_component_name() + "_control");
        }
        io_board_->set_logger(logger_);
        io_board_->set_error_callback(
            [this](const IoBoard::ErrorEvent& ev) {
                if (ev.active) {
                    RCLCPP_ERROR(
                        logger_, "[CanTester] IoBoard 错误: %s (detail=%u res=0x%02X count=%lu)",
                        IoBoard::error_code_name(ev.code), ev.detail, ev.resource,
                        static_cast<unsigned long>(ev.count));
                } else {
                    RCLCPP_INFO(
                        logger_, "[CanTester] IoBoard 错误已恢复: %s (count=%lu)",
                        IoBoard::error_code_name(ev.code), static_cast<unsigned long>(ev.count));
                }
            },
            5000);
        apply_profile(*io_board_, profile_);

        param_cb_ =
            add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                for (const auto& p : params) {
                    if (p.get_name() == "pwm_value" && !valid_pwm(p.as_int())) {
                        result.successful = false;
                        result.reason = "PWM outside profile limits";
                        return result;
                    }
                }
                for (const auto& p : params) {
                    const auto& name = p.get_name();
                    if (name == "estop") {
                        estop_.store(p.as_bool());
                        if (p.as_bool())
                            stop_pending_.store(true);
                    } else if (name == "rearm" && p.as_bool()) {
                        rearm_req_.store(true);
                    } else if (
                        name == "tx_enable"
                        && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
                        tx_enable_.store(p.as_bool(), std::memory_order_relaxed);
                    } else if (
                        name == "pause_once"
                        && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL && p.as_bool()) {
                        pause_tx_ticks_.store(500, std::memory_order_relaxed);
                    } else if (
                        name == "pause_pwm_once"
                        && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL && p.as_bool()) {
                        pause_pwm_ticks_.store(500, std::memory_order_relaxed);
                    } else if (
                        name == "pwm_value"
                        && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                        pwm_value_.store(
                            static_cast<std::uint16_t>(
                                p.as_int() == -1 ? default_pwm_ : p.as_int()),
                            std::memory_order_relaxed);
                    } else if (
                        name == "reconfigure"
                        && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL && p.as_bool()) {
                        reconfigure_req_.store(true, std::memory_order_relaxed);
                    }
                }
                return result;
            });

        RCLCPP_WARN(
            logger_,
            "[CanTester] CanIoBoard V2.0 启动: bus=%s | node=%u | base_id=0x%03X | "
            "profile=%s | session=0x%04X | arm=%d",
            use_can1 ? "CAN1" : "CAN2", cfg.node_id, io_board_->base_can_id(), profile_.c_str(),
            io_board_->session(), cfg.arm_after_commit ? 1 : 0);

        use_can1_ = use_can1;
        board_serial_ = board_serial;
    }

    void before_updating() override {
        if (profile_ == "terminal") {
            // ros2 launch does not forward stdin. Keep the terminal in canonical mode.
            tty_ = ::open("/dev/tty", O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (tty_ < 0 || ::tcgetpgrp(tty_) != ::getpgrp())
                RCLCPP_WARN(
                    logger_, "没有可用的前台 /dev/tty，仅监测输入（请在交互式终端直接运行 launch-rmcs）");
            else
                show_help();
        }
        cboard_ =
            std::make_unique<CBoardBridge>(logger_, *this, use_can1_, *io_board_, board_serial_);
    }

    void update() override {
        ++tick_;
        const auto now_ns = IoBoard::steady_now_ns();

        io_board_->update_status(now_ns);
        const bool stop = stop_pending_.exchange(false) || estop_.load();
        io_board_->set_estop(stop);
        if (rearm_req_.exchange(false) && !stop
            && io_board_->sync_state() == IoBoard::SyncState::kReady)
            io_board_->set_arm_enabled(true);
        if (profile_ == "terminal") {
            if (io_board_->needs_rearm() || stop)
                release_output();
            if (mixed_.active)
                update_mixed(now_ns);
            if (tick_ % 20 == 0)
                read_command(now_ns, stop);
            *target_ = Target{level_ == 1, servo_ == 2 ? pulse_ : 0, mixed_.active};
        } else {
            io_board_->pwm_write(IoBoard::Pin::kPa0, pwm_value_.load(std::memory_order_relaxed));
        }

        IoBoard::EdgeEvent ev{};
        while (io_board_->pop_edge_event(ev)) {
            RCLCPP_INFO(
                logger_, "[CanTester] 40B 边沿事件: Pin=%u logic=%d seq=%u ver=%u ts=%u us", ev.pin,
                ev.logic_level ? 1 : 0, ev.event_seq, ev.ver, ev.timestamp_us);
        }

        if (reconfigure_req_.exchange(false, std::memory_order_relaxed)) {
            RCLCPP_WARN(logger_, "[CanTester] 触发运行期重新配置 (reconfigure)");
            io_board_->reconfigure();
        }

        stop_this_tick_ = stop;
    }

private:
    struct Target {
        bool high;
        int pulse;
        bool mixed;
    };
    OutputInterface<Target> target_;
    bool stop_this_tick_ = false;

    // Independent controller: no device reference and no CAN knowledge.
    class TerminalControl final : public rmcs_executor::Component {
    public:
        TerminalControl() {
            register_input("/can_tester/target", target_);
            register_input("/can_tester/io/enabled", enabled_);
            register_input("/can_tester/di1_pb14", pressed_);
            register_input("/can_tester/di1_pb14/valid", di_valid_);
            register_input("/can_tester/adc_pa5", adc_);
            register_input("/can_tester/adc_pa5/valid", adc_valid_);
            register_output("/can_tester/pa4", high_, false);
            register_output("/can_tester/pa2_us", pulse_, std::numeric_limits<double>::quiet_NaN());
        }

        void update() override {
            const auto& t = *target_;
            *high_ = t.high;
            // In mixed mode, only move after the loopback confirms the new level.
            // Retain the previous pulse during the short GPIO propagation delay.
            if (!*enabled_ || !t.pulse
                || (t.mixed && (!*di_valid_ || !*adc_valid_ || *adc_ > 4095)))
                *pulse_ = std::numeric_limits<double>::quiet_NaN();
            else if (!t.mixed || *pressed_ != t.high)
                *pulse_ = t.pulse;
        }

    private:
        InputInterface<Target> target_;
        InputInterface<bool> enabled_, pressed_, di_valid_, adc_valid_;
        InputInterface<std::uint16_t> adc_;
        OutputInterface<bool> high_;
        OutputInterface<double> pulse_;
    };

    class Command final : public rmcs_executor::Component {
    public:
        explicit Command(CanTester& owner)
            : owner_(owner) {}
        void update() override { owner_.send_commands(); }

    private:
        CanTester& owner_;
    };

    void send_commands() {
        const auto now_ns = IoBoard::steady_now_ns();
        const bool stop = stop_this_tick_;
        auto tx_pause = pause_tx_ticks_.load(std::memory_order_relaxed);
        if (tx_pause > 0) {
            pause_tx_ticks_.store(tx_pause - 1, std::memory_order_relaxed);
            if (tx_pause == 500)
                RCLCPP_WARN(logger_, "[CanTester] >>> 停发全部帧 500 ms（保持接收）...");
            if (tx_pause == 1)
                RCLCPP_WARN(
                    logger_,
                    "[CanTester] <<< 恢复发送，超时后只读重连，待 READY 后设置 rearm=true");
        }

        auto pwm_pause = pause_pwm_ticks_.load(std::memory_order_relaxed);
        if (pwm_pause > 0) {
            pause_pwm_ticks_.store(pwm_pause - 1, std::memory_order_relaxed);
            if (pwm_pause == 500)
                RCLCPP_WARN(
                    logger_, "[CanTester] >>> 仅停发 403/404/405 500 ms（保持 400 心跳）...");
            if (pwm_pause == 1)
                RCLCPP_WARN(logger_, "[CanTester] <<< 恢复发送 PWM 控制帧");
        }

        const bool tx_active = tx_enable_.load(std::memory_order_relaxed) && (tx_pause == 0);
        const bool allow_ctrl = (pwm_pause == 0);

        if (tx_active || stop) {
            cboard_->transmit_step(now_ns, allow_ctrl, trace_tx_);
        }

        if (profile_ == "terminal") {
            const auto sys = io_board_->system_status();
            const auto drive = io_board_->diagnostics().output_drive_mask;
            const auto remaining = std::max(tx_pause, pwm_pause);
            if (drive != last_drive_ || sys.status_bits != last_bits_
                || (remaining && remaining % 100 == 0)) {
                RCLCPP_INFO(
                    logger_, "TX=%s FSM=%s | 408 hb=%u en=%d timeout=%d | 40F #%lu drive=0x%04X",
                    !tx_active    ? "PAUSED"
                    : !allow_ctrl ? "HEARTBEAT"
                                  : "RUN",
                    sync_state_name(io_board_->sync_state()), sys.heartbeat, sys.enabled(),
                    sys.timeout(), static_cast<unsigned long>(io_board_->rx_40f_count()), drive);
                last_drive_ = drive;
                last_bits_ = sys.status_bits;
            }
        }

        if ((tick_ % report_period_ticks_) == 0) {
            report(now_ns, tx_active, allow_ctrl);
        }
    }

private:
    using Pin = IoBoard::Pin;
    int tty_ = -1;
    int servo_ = -1;
    int pulse_ = 0;
    int level_ = -1;
    std::uint16_t last_drive_ = 0;
    std::uint8_t last_bits_ = 0;

    struct MixedTest {
        bool active = false;
        int step = 0;
        std::int64_t deadline = 0;
        std::uint64_t status = 0, inputs = 0, edges = 0, adc = 0, diag = 0, bad = 0;
        std::uint64_t previous_adc = 0, previous_diag = 0;
    } mixed_;

    void start_mixed(std::int64_t now) {
        auto& b = *io_board_;
        if (b.error_mask() || b.diagnostics().output_drive_mask
            || !(b.digital_inputs().valid & 0x0200) || !b.digital_read_raw(Pin::kPb14)) {
            RCLCPP_WARN(logger_, "mixed 需要无故障、无驱动且 PB14 上拉有效");
            return;
        }
        if (!b.set_timer_frequency(IoBoard::Timer::kTim2, 50)
            || !b.request_pwm(
                Pin::kPa2,
                {.unit = IoBoard::PwmUnit::kMicrosecond, .min_limit = 1000, .max_limit = 2000})
            || !b.request_digital_output(Pin::kPa4, {.initial_high = true})) {
            b.release_pin(Pin::kPa2);
            b.release_pin(Pin::kPa4);
            RCLCPP_ERROR(logger_, "mixed 配置失败");
            return;
        }
        servo_ = 2;
        pulse_ = 1500;
        level_ = 1;
        mixed_ = {.active = true, .deadline = now + 1'000'000'000, .bad = b.rx_bad_count()};
        RCLCPP_INFO(logger_, "mixed 开始，等待重配完成，off 可中止");
    }

    void update_mixed(std::int64_t now) {
        auto& b = *io_board_;
        auto& m = mixed_;
        const auto sys = b.system_status();
        const auto drive = b.diagnostics().output_drive_mask;
        const bool ready = b.sync_state() == IoBoard::SyncState::kReady && b.is_online(now)
                        && sys.enabled() && !sys.timeout() && drive == 0x4004;
        if (!tx_enable_.load() || pause_tx_ticks_.load() || pause_pwm_ticks_.load()
            || b.rx_bad_count() != m.bad
            || (m.step && (!ready || b.error_mask() || sys.last_error))) {
            RCLCPP_ERROR(
                logger_, "mixed 中断 step=%d drive=%04X err=%u", m.step, drive, sys.last_error);
            release_output();
            return;
        }
        if (now < m.deadline)
            return;
        const auto di = b.digital_inputs();
        const auto adc = b.adc_read(Pin::kPa5);
        const auto edges = b.rx_40b_count();
        const auto frames = b.rx_40c_count();
        const auto diag = b.rx_40f_count();
        if (!ready || b.error_mask() || sys.last_error || !(di.valid & 0x0200)
            || b.digital_read_raw(Pin::kPb14) != bool(level_)
            || b.digital_read_logic(Pin::kPb14) == bool(level_) || adc > 4095
            || (m.step
                && (edges - m.edges != static_cast<unsigned>(m.step) || frames == m.previous_adc
                    || diag == m.previous_diag))) {
            RCLCPP_ERROR(
                logger_,
                "mixed 校验失败 step=%d PA4=%d raw=%04X valid=%04X 40B=%lu PA5=%u drive=%04X "
                "err=%u",
                m.step, level_, di.raw, di.valid, static_cast<unsigned long>(edges), adc, drive,
                sys.last_error);
            release_output();
            return;
        }
        if (!m.step) {
            m.status = b.rx_408_count();
            m.inputs = b.rx_40a_count();
            m.edges = edges;
            m.adc = frames;
            m.diag = diag;
        }
        // Hold each servo target for two GPIO transitions (one second).
        constexpr std::array<int, 10> pulses{1500, 1250, 1750, 1250, 1750,
                                             1250, 1750, 1250, 1750, 1500};
        if (m.step == static_cast<int>(pulses.size()) * 2) {
            RCLCPP_INFO(
                logger_, "mixed 通过 %d 次回环 | 408=%lu 40A=%lu 40B=%lu 40C=%lu 40F=%lu", m.step,
                static_cast<unsigned long>(b.rx_408_count() - m.status),
                static_cast<unsigned long>(b.rx_40a_count() - m.inputs),
                static_cast<unsigned long>(edges - m.edges),
                static_cast<unsigned long>(frames - m.adc),
                static_cast<unsigned long>(diag - m.diag));
            release_output();
            return;
        }
        m.previous_adc = frames;
        m.previous_diag = diag;
        pulse_ = pulses[m.step / 2];
        level_ = !level_;
        ++m.step;
        m.deadline = now + 500'000'000;
    }

    void show_help() {
        RCLCPP_INFO(
            logger_,
            "命令后按回车 | PB14 H10.1 接 GND H10.8 测按下，断开测释放 | PA5 H10.7 ADC\n"
            "mixed 空载 PA2 + PA4 接 PB14，先移除接地线，自动测试 20 次，off 中止\n"
            "high / low 驱动 PA4 H10.6（先移除接地线） | off 释放信号，供电仍在\n"
            "pa0 / pa1 / pa2 选一路 → 核对供电、舵机空载 → on 中位 1500us | + / - 步进 50us "
            "(1000..2000)\n"
            "舵机已开启时 min / mid / max 直接切到 1000 / 1500 / 2000us，仅空载测试\n"
            "pwm_pause 仅停发舵机指令 500ms，保留心跳，随后自动恢复原脉宽\n"
            "换线前 off 并等 READY、drive=0 | pause 空载停发 500ms | arm 恢复使能 | ? 帮助");
    }

    void release_output() {
        mixed_.active = false;
        if (pulse_)
            io_board_->release_pin(static_cast<Pin>(servo_));
        if (level_ >= 0)
            io_board_->release_pin(Pin::kPa4);
        servo_ = level_ = -1;
        pulse_ = 0;
    }

    void read_command(std::int64_t now, bool stop) {
        if (tty_ < 0)
            return;
        if (::tcgetpgrp(tty_) != ::getpgrp()) {
            release_output();
            return;
        }
        char line[64];
        const auto n = ::read(tty_, line, sizeof(line));
        if (n <= 0)
            return;
        // Discard the entire line on overflow, including any valid-looking suffix.
        if (line[n - 1] != '\n') {
            discard_line_ = true;
            return;
        }
        if (std::exchange(discard_line_, false))
            return;
        const std::string_view cmd(line, n - 1);
        auto& board = *io_board_;
        if (cmd == "off") {
            release_output();
            RCLCPP_INFO(logger_, "已请求释放，检查 drive 掩码");
        } else if (cmd == "?") {
            show_help();
        } else if (
            mixed_.active || stop || !tx_enable_.load() || pause_tx_ticks_.load()
            || pause_pwm_ticks_.load() || !board.is_online(now)
            || board.sync_state() != IoBoard::SyncState::kReady) {
            RCLCPP_WARN(logger_, "命令未执行，等待在线 READY 且发送正常");
        } else if (cmd == "arm") {
            board.set_arm_enabled(true);
        } else if (board.needs_rearm() || !board.system_status().enabled()) {
            RCLCPP_WARN(logger_, "只读，输入 arm 重新使能");
        } else if (cmd == "mixed" && servo_ < 0 && level_ < 0) {
            start_mixed(now);
        } else if (cmd == "pause") {
            pause_tx_ticks_.store(500);
        } else if (cmd == "pwm_pause" && pulse_) {
            pause_pwm_ticks_.store(500);
        } else if ((cmd == "high" || cmd == "low") && servo_ < 0) {
            const bool high = cmd == "high";
            if (level_ < 0 && !board.request_digital_output(Pin::kPa4, {.initial_high = high}))
                return;
            level_ = high;
        } else if ((cmd == "pa0" || cmd == "pa1" || cmd == "pa2") && !pulse_ && level_ < 0) {
            servo_ = cmd.back() - '0';
            RCLCPP_INFO(logger_, "已选 PA%d，确认空载后输入 on 启动 50Hz / 1500us", servo_);
        } else if (cmd == "on" && servo_ >= 0 && !pulse_) {
            const auto pin = static_cast<Pin>(servo_);
            if (board.set_timer_frequency(IoBoard::Timer::kTim2, 50)
                && board.request_pwm(
                    pin, {.unit = IoBoard::PwmUnit::kMicrosecond,
                          .min_limit = 1000,
                          .max_limit = 2000})) {
                pulse_ = 1500;
                if (servo_ != 2)
                    board.pwm_write(pin, pulse_);
            }
        } else if (
            pulse_ && (cmd == "+" || cmd == "-" || cmd == "min" || cmd == "mid" || cmd == "max")) {
            if (cmd == "+" || cmd == "-")
                pulse_ = std::clamp(pulse_ + (cmd == "+" ? 50 : -50), 1000, 2000);
            else
                pulse_ = cmd == "min" ? 1000 : cmd == "max" ? 2000 : 1500;
            if (servo_ != 2)
                board.pwm_write(static_cast<Pin>(servo_), pulse_);
        } else {
            RCLCPP_WARN(logger_, "命令无效或当前模式不支持，切换前先 off，输入 ? 查看帮助");
        }
    }
    bool discard_line_ = false;

    bool valid_pwm(std::int64_t value) const {
        if (value == -1)
            return true;
        if (profile_ == "dart_io")
            return value >= 500 && value <= 2500;
        return value >= 0 && value <= 65535;
    }
    static void apply_profile(IoBoard& board, const std::string& profile) {
        if (profile == "pwm_demo") {
            board.set_timer_frequency(IoBoard::Timer::kTim2, 50);
            board.request_pwm(
                IoBoard::Pin::kPa0,
                IoBoard::PwmConfig{.unit = IoBoard::PwmUnit::kDuty, .inverted = false},
                "/can_tester/pwm0");
            return;
        }

        if (profile == "dart_io") {
            const IoBoard::InputConfig di_cfg{
                .pull = librmcs::data::GpioPull::kUp,
                .invert = true,
                .rising_edge = true,
                .falling_edge = true,
                .capture_timestamp = false,
                .debounce_ms = 3,
                .period_ms = 10,
            };
            board.request_digital_input(IoBoard::Pin::kPb14, di_cfg, "/can_tester/di1_pb14");
            board.request_digital_input(IoBoard::Pin::kPb15, di_cfg, "/can_tester/di2_pb15");
            board.request_digital_input(IoBoard::Pin::kPb6, di_cfg, "/can_tester/di3_pb6");
            board.request_digital_input(IoBoard::Pin::kPb13, di_cfg, "/can_tester/di4_pb13");
            board.request_digital_input(IoBoard::Pin::kPb7, di_cfg, "/can_tester/di5_pb7");
            board.set_timer_frequency(IoBoard::Timer::kTim2, 50);
            board.request_pwm(
                IoBoard::Pin::kPa0,
                IoBoard::PwmConfig{
                    .unit = IoBoard::PwmUnit::kMicrosecond,
                    .inverted = false,
                    .min_limit = 500,
                    .max_limit = 2500,
                },
                "/can_tester/pwm0");
            return;
        }

        if (profile == "terminal")
            board.request_adc(IoBoard::Pin::kPa5, 20, "/can_tester/adc_pa5");

        // 默认 minimal_di：严格按文档“最短联调流程”配置 PB14 (Pin 9)
        board.request_digital_input(
            IoBoard::Pin::kPb14,
            IoBoard::InputConfig{
                .pull = librmcs::data::GpioPull::kUp,
                .invert = true,
                .rising_edge = true,
                .falling_edge = true,
                .capture_timestamp = false,
                .debounce_ms = 3,
                .period_ms = 10,
            },
            "/can_tester/di1_pb14");
    }

    static const char* sync_state_name(IoBoard::SyncState s) noexcept {
        switch (s) {
        case IoBoard::SyncState::kIdle: return "IDLE";
        case IoBoard::SyncState::kWaitHello: return "WAIT_HELLO";
        case IoBoard::SyncState::kWaitBegin: return "WAIT_BEGIN";
        case IoBoard::SyncState::kWaitConfigItem: return "WAIT_401";
        case IoBoard::SyncState::kWaitCommit: return "WAIT_COMMIT";
        case IoBoard::SyncState::kWaitArm: return "WAIT_ARM";
        case IoBoard::SyncState::kWaitFreshStatus: return "WAIT_STATUS";
        case IoBoard::SyncState::kStopped: return "STOPPED";
        case IoBoard::SyncState::kRejected: return "REJECTED";
        case IoBoard::SyncState::kOffline: return "OFFLINE";
        case IoBoard::SyncState::kReady: return "READY";
        default: return "UNKNOWN";
        }
    }

    void report(std::int64_t now_ns, bool tx_active, bool allow_ctrl) {
        const auto sys = io_board_->system_status();
        const auto di = io_board_->digital_inputs();
        const auto diag = io_board_->diagnostics();

        const auto c408 = io_board_->rx_408_count();
        const auto c40a = io_board_->rx_40a_count();
        const auto c40b = io_board_->rx_40b_count();
        const auto c40f = io_board_->rx_40f_count();
        const double win_s = static_cast<double>(report_period_ticks_) / 1000.0;
        const auto hz408 =
            static_cast<unsigned long>(static_cast<double>(c408 - prev_408_) / win_s + 0.5);
        const auto hz40a =
            static_cast<unsigned long>(static_cast<double>(c40a - prev_40a_) / win_s + 0.5);
        prev_408_ = c408;
        prev_40a_ = c40a;

        const bool online = io_board_->is_online(now_ns);
        if (profile_ == "terminal") {
            const auto adc = io_board_->adc_read(Pin::kPa5);
            const auto pb14 = !(di.valid & 0x0200)                      ? "无效"
                            : io_board_->digital_read_logic(Pin::kPb14) ? "按下"
                                                                        : "释放";
            char output[40] = "无";
            if (mixed_.active)
                std::snprintf(
                    output, sizeof(output), "PA2=%dus PA4=%d step=%d", pulse_, level_, mixed_.step);
            else if (pulse_)
                std::snprintf(output, sizeof(output), "PA%d=%dus", servo_, pulse_);
            else if (level_ >= 0)
                std::snprintf(output, sizeof(output), "PA4=%d", level_);
            char sample[12] = "--";
            if (adc <= 4095)
                std::snprintf(sample, sizeof(sample), "%u", adc);
            RCLCPP_INFO(
                logger_,
                "%s %s%s | 408/40A=%lu/%luHz | PB14=%s raw=%04X valid=%04X 边沿=%lu | PA5=%s/4095 "
                "| 命令=%s drive=0x%04X | err=%u bad=%lu",
                online ? "ONLINE" : "OFFLINE", sync_state_name(io_board_->sync_state()),
                !tx_active                                   ? " 停发"
                : io_board_->needs_rearm() || !sys.enabled() ? " 只读"
                                                             : "",
                hz408, hz40a, pb14, di.raw, di.valid, static_cast<unsigned long>(c40b), sample,
                output, diag.output_drive_mask, sys.last_error,
                static_cast<unsigned long>(io_board_->rx_bad_count()));
            return;
        }
        const auto age = io_board_->last_408_age_ms(now_ns);

        RCLCPP_INFO(
            logger_,
            "\n========== CanIoBoard V2.0 (%s | FSM=%s) ==========\n"
            "TX Active=%s (ctrl=%s) | Session=0x%04X (board=0x%04X) | Ver=%u (board=%u)\n"
            "408: %lu Hz (age=%ld ms) | bits=0x%02X [sess=%d cfg=%d en=%d to=%d bus_err=%d] | "
            "hb=%u err=%u clk=%uMHz\n"
            "40A: %lu Hz | raw=0x%04X logic=0x%04X valid=0x%04X | PB14(Pin9)=%d\n"
            "40B events=%lu | 40F(%lu): TEC=%u REC=%u bus_fault=%u drop=%u drive_mask=0x%04X | "
            "bad=%lu\n"
            "PWM0(PA0) cmd=%u\n"
            "====================================================",
            online ? "ONLINE" : "OFFLINE",
            io_board_->needs_rearm() && io_board_->sync_state() == IoBoard::SyncState::kReady
                ? "READY (rearm required)"
                : sync_state_name(io_board_->sync_state()),
            tx_active ? "YES" : "PAUSED", allow_ctrl ? "YES" : "PAUSED", io_board_->session(),
            sys.session, io_board_->active_ver(), sys.active_ver, hz408, static_cast<long>(age),
            sys.status_bits, sys.has_session() ? 1 : 0, sys.configured() ? 1 : 0,
            sys.enabled() ? 1 : 0, sys.timeout() ? 1 : 0, sys.bus_fault() ? 1 : 0, sys.heartbeat,
            sys.last_error, sys.clock_mhz, hz40a, di.raw, di.logic, di.valid,
            io_board_->digital_read_logic(IoBoard::Pin::kPb14) ? 1 : 0,
            static_cast<unsigned long>(c40b), static_cast<unsigned long>(c40f), diag.tec, diag.rec,
            diag.bus_fault_count, diag.event_drop_count, diag.output_drive_mask,
            static_cast<unsigned long>(io_board_->rx_bad_count()),
            pwm_value_.load(std::memory_order_relaxed));
    }

    bool read_bool(const char* name, bool def) const {
        if (!has_parameter(name))
            return def;
        return get_parameter(name).as_bool();
    }

    std::int64_t read_int(const char* name, std::int64_t def) const {
        if (!has_parameter(name))
            return def;
        return get_parameter(name).as_int();
    }

    struct CBoardBridge final : librmcs::board::CBoard::Callback {
        CBoardBridge(
            rclcpp::Logger logger, rclcpp::Node& node, bool use_can1, IoBoard& io_board,
            std::string_view board_serial)
            : logger_(logger)
            , node_(node)
            , use_can1_(use_can1)
            , io_board_(io_board) {
            board_ = std::make_unique<librmcs::board::CBoard>(*this, board_serial);
        }

        void transmit_step(std::int64_t now_ns, bool allow_ctrl, bool trace_tx) {
            try {
                auto builder = board_->start_transmit();
                const auto& bus = use_can1_ ? Spec::kCans.kCan1 : Spec::kCans.kCan2;
                io_board_.step_tx(
                    now_ns,
                    [&](std::uint32_t can_id, std::span<const std::byte> payload) {
                        // Trace changes at the transport boundary, independently of the requested
                        // target.
                        if (trace_tx && can_id == io_board_.base_can_id() + 2 && payload.size() == 8) {
                            const int pa4 = (std::to_integer<unsigned>(payload[5]) >> 6) & 1;
                            if (pa4 != last_pa4_) {
                                RCLCPP_INFO(logger_, "402 TX PA4=%d", pa4);
                                last_pa4_ = pa4;
                            }
                        }
                        if (trace_tx && can_id == io_board_.base_can_id() + 3 && payload.size() == 8) {
                            const int pa2 = std::to_integer<int>(payload[6])
                                          + 256 * std::to_integer<int>(payload[7]);
                            if (pa2 != last_pa2_) {
                                RCLCPP_INFO(logger_, "403 TX PA2=%dus", pa2);
                                last_pa2_ = pa2;
                            }
                        }
                        builder.can_transmit(
                            bus, {
                                     .can_id = can_id,
                                     .can_data = payload,
                                 });
                    },
                    allow_ctrl);
            } catch (const std::exception& e) {
                RCLCPP_ERROR_THROTTLE(
                    logger_, *node_.get_clock(), 1000, "[CanTester] can_transmit failed: %s",
                    e.what());
            }
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            const auto& expected_bus = use_can1_ ? Spec::kCans.kCan1 : Spec::kCans.kCan2;
            if (can != expected_bus)
                return;
            if (data.is_extended_can_id || data.is_remote_transmission)
                return;
            io_board_.store_status(data.can_id, data.can_data);
        }

    private:
        rclcpp::Logger logger_;
        rclcpp::Node& node_;
        int last_pa4_ = -1, last_pa2_ = 0;
        bool use_can1_;
        IoBoard& io_board_;
        std::unique_ptr<librmcs::board::CBoard> board_;
    };

    rclcpp::Logger logger_;
    std::atomic<bool> rearm_req_{}, estop_{}, stop_pending_{};
    std::uint16_t default_pwm_{};
    bool use_can1_{};
    std::string board_serial_;
    std::string profile_{"minimal_di"};
    bool trace_tx_{false};
    std::uint64_t report_period_ticks_{1000};
    std::uint64_t tick_{0};
    std::uint64_t prev_408_{0};
    std::uint64_t prev_40a_{0};

    std::atomic<bool> tx_enable_{true};
    std::atomic<std::uint64_t> pause_tx_ticks_{0};
    std::atomic<std::uint64_t> pause_pwm_ticks_{0};
    std::atomic<std::uint16_t> pwm_value_{0};
    std::atomic<bool> reconfigure_req_{false};

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    std::unique_ptr<IoBoard> io_board_;
    std::unique_ptr<CBoardBridge> cboard_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::CanTester, rmcs_executor::Component)
