#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <librmcs/data/datas.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::hardware::device {

// ═════════════════════════════════════════════════════════════════════════════
// CanIoBoard (CanIoBoard V2.0 · C6T6 上位机设备驱动)
//
//   协议摘要：
//     - Classic CAN 2.0A，标准帧，1 Mbps，DLC = 8，小端序
//     - ID = 0x400 + 16 * node + offset (node: 0..15, 默认 0 -> 0x400..0x40F)
//     - 事务式配置：HELLO -> BEGIN -> 逐条 401 等 409 -> COMMIT -> ARM -> 周期心跳
//     - 周期控制：402 (数字输出), 403/404/405 (PWM), 406 (UART TX)
//     - 状态反馈：408 (50Hz系统), 40A (数字输入), 40B (边沿事件), 40C (ADC),
//                 40D (UART RX), 40E (查询应答), 40F (10Hz CAN诊断)
//
//   参考 dji_motor.hpp / lk_motor.hpp 组织方式：
//     - 非总线独占设备，通过 store_status() 接板卡 can_receive_callback()
//     - 通过 update_status() 刷新输出接口
//     - 通过 step_tx(now_ns, transmit_fn) 驱动配置状态机、心跳、控制帧与超时重连
// ═════════════════════════════════════════════════════════════════════════════
class CanIoBoard {
public:
    enum class Pin : std::uint8_t {
        kPa0 = 0,
        kPa1 = 1,
        kPa2 = 2,
        kPa3 = 3,
        kPa6 = 4,
        kPa7 = 5,
        kPb0 = 6,
        kPb1 = 7,
        kPb2 = 8,
        kPb14 = 9,
        kPb15 = 10,
        kPb6 = 11,
        kPb13 = 12,
        kPb7 = 13,
        kPa4 = 14,
        kPa5 = 15,
    };

    enum class Timer : std::uint8_t {
        kTim2 = 0,                   // Pin 0..3
        kTim3 = 1,                   // Pin 4..7
    };

    enum class PwmUnit : std::uint8_t {
        kDuty = 0,                   // 0..65535 (65535 = 100%)
        kMicrosecond = 1,            // us
    };

    enum class SyncState : std::uint8_t {
        kIdle = 0,
        kWaitHello,
        kWaitBegin,
        kWaitConfigItem,
        kWaitCommit,
        kWaitArm,
        kWaitFreshStatus,
        kOffline,
        kStopped,
        kRejected,
        kReady,
    };

    struct InputConfig {
        librmcs::data::GpioPull pull = librmcs::data::GpioPull::kUp;
        bool invert = false;
        bool rising_edge = false;
        bool falling_edge = false;
        // bit3 为固件保留的时间戳请求位：40B 事件始终带 1ms 粒度时间戳，默认保持 false。
        bool capture_timestamp = false;
        bool immediate = false;
        std::uint8_t debounce_ms = 3;
        std::uint8_t period_ms = 10; // 0=关闭周期上报，非零最小 5ms；40A 按组内非零周期最小值反馈
    };

    struct OutputConfig {
        bool open_drain = false;
        bool initial_high = false;
    };

    struct PwmConfig {
        PwmUnit unit = PwmUnit::kMicrosecond;
        bool inverted = false;
        std::uint16_t min_limit = 0;
        std::uint16_t max_limit = 0; // 0 表示不额外发送 0x0C 限幅帧（保持默认 0..满量程）
    };

    struct Config {
        std::uint8_t node_id = 0;
        std::uint16_t initial_session = 0;
        std::uint32_t heartbeat_period_ms = 10;    // 400 心跳建议 10ms
        std::uint32_t control_period_ms = 10;      // 402..405 建议 10..20ms (50..100Hz)
        std::uint32_t ack_timeout_ms = 50;         // 409 超时重传 50ms
        std::uint32_t online_timeout_ms = 300;     // 408 离线判定
        std::uint32_t feedback_timeout_ms = 300; // DI/ADC freshness floor, at least 3 periods
        std::uint32_t error_remind_interval_ms = 5000; // 持续错误提醒间隔 (0=仅边沿触发)
        std::uint8_t max_retries = 5;              // 连续失败重开会话
        bool arm_after_commit = true;              // false=只读模式（COMMIT后无需ARM）
        bool estop = false;
    };

    enum class ErrorCode : std::uint32_t {
        kNone = 0,
        kOffline = 1U << 0,         // 408 超时失联
        kBoardTimeout = 1U << 1,    // 408 bit3: 下位机心跳超时态
        kSessionMismatch = 1U << 2, // 复位或 session/ver 失配
        kConfigRejected = 1U << 3,  // 409 返回非 0
        kRetryExhausted = 1U << 4,  // 连续重传超限
        kBusFault = 1U << 5,        // 408 bit5: 总线/队列故障
        kEventLost = 1U << 6,       // 408 bit6 或本地 40B 队列溢出
        kUartError = 1U << 7,       // 408 bit7: UART 异常
        kNeedRearm = 1U << 8,       // 故障/急停后锁存，需显式重新 ARM
    };

    struct ErrorEvent {
        ErrorCode code = ErrorCode::kNone;
        bool active = false;           // true=发生/持续提醒, false=恢复
        std::uint8_t detail = 0;       // 如 409 result 或 408 last_error
        std::uint8_t resource = 0xFF;  // 触发资源/Pin，0xFF 表示整板
        std::uint64_t count = 0;       // 累计触发次数
        std::int64_t time_ns = 0;
    };

    using ErrorCallback = std::function<void(const ErrorEvent&)>;

    static constexpr const char* error_code_name(ErrorCode code) noexcept {
        switch (code) {
        case ErrorCode::kOffline: return "OFFLINE";
        case ErrorCode::kBoardTimeout: return "BOARD_TIMEOUT";
        case ErrorCode::kSessionMismatch: return "SESSION_MISMATCH";
        case ErrorCode::kConfigRejected: return "CONFIG_REJECTED";
        case ErrorCode::kRetryExhausted: return "RETRY_EXHAUSTED";
        case ErrorCode::kBusFault: return "BUS_FAULT";
        case ErrorCode::kEventLost: return "EVENT_LOST";
        case ErrorCode::kUartError: return "UART_ERROR";
        case ErrorCode::kNeedRearm: return "NEED_REARM";
        default: return "NONE";
        }
    }

    struct SystemStatus {
        std::uint8_t status_bits = 0;
        std::uint8_t last_sys_seq = 0;
        std::uint8_t heartbeat = 0;
        std::uint8_t active_ver = 0;
        std::uint16_t session = 0;
        std::uint8_t last_error = 0;
        std::uint8_t clock_mhz = 0;

        [[nodiscard]] constexpr bool has_session() const noexcept {
            return (status_bits & 0x01U) != 0U;
        }
        [[nodiscard]] constexpr bool configured() const noexcept {
            return (status_bits & 0x02U) != 0U;
        }
        [[nodiscard]] constexpr bool enabled() const noexcept {
            return (status_bits & 0x04U) != 0U;
        }
        [[nodiscard]] constexpr bool timeout() const noexcept {
            return (status_bits & 0x08U) != 0U;
        }
        [[nodiscard]] constexpr bool configuring() const noexcept {
            return (status_bits & 0x10U) != 0U;
        }
        [[nodiscard]] constexpr bool bus_fault() const noexcept {
            return (status_bits & 0x20U) != 0U;
        }
        [[nodiscard]] constexpr bool event_lost() const noexcept {
            return (status_bits & 0x40U) != 0U;
        }
        [[nodiscard]] constexpr bool uart_error() const noexcept {
            return (status_bits & 0x80U) != 0U;
        }
    };

    struct DigitalInputSnapshot {
        std::uint16_t raw = 0;
        std::uint16_t logic = 0;
        std::uint16_t valid = 0;
        std::uint8_t seq = 0;
        std::uint8_t ver = 0;
    };

    struct EdgeEvent {
        std::uint8_t pin = 0;
        bool logic_level = false;
        std::uint8_t event_seq = 0;
        std::uint8_t ver = 0;
        std::uint32_t timestamp_us = 0;
    };

    struct DiagnosticStatus {
        std::uint8_t tec = 0;
        std::uint8_t rec = 0;
        std::uint8_t bus_fault_count = 0;
        std::uint8_t event_drop_count = 0;
        std::uint16_t output_drive_mask = 0;
        std::uint8_t uart_fault = 0;
        std::uint8_t last_error = 0;
    };

    struct ConfigItem {
        std::uint8_t opcode = 0;
        std::uint8_t resource = 0;
        std::array<std::uint8_t, 4> params{};
    };

    static constexpr std::size_t kPinCount = 16;
    static constexpr std::size_t kAdcCount = 10;
    static constexpr std::size_t kMaxConfigItems = 64;

    CanIoBoard()
        : CanIoBoard(Config{}, nullptr, nullptr) {}

    explicit CanIoBoard(
        const Config& cfg, rmcs_executor::Component* status_component = nullptr,
        rmcs_executor::Component* command_component = nullptr)
        : cfg_(cfg)
        , status_component_(status_component)
        , command_component_(command_component)
        , session_(
              cfg.initial_session == 0 ? static_cast<std::uint16_t>(steady_now_ns())
                                       : cfg.initial_session)
        , logger_(rclcpp::get_logger("can_io_board")) {
        cfg_.node_id = static_cast<std::uint8_t>(std::min<std::uint8_t>(cfg_.node_id, 15));
        base_id_ = static_cast<std::uint32_t>(0x400U + 16U * cfg_.node_id);
        for (auto& v : adc_values_)
            v.store(0xFFFFU, std::memory_order_relaxed);
    }

    // Register ports during component construction. The command partner must run
    // after status even when no external controller is connected.
    CanIoBoard(
        rmcs_executor::Component& status, rmcs_executor::Component& command,
        const std::string& prefix, const Config& cfg)
        : CanIoBoard(cfg, &status, &command) {
        if (&status == &command || prefix.empty())
            throw std::invalid_argument("CanIoBoard requires separate components and a prefix");
        status.register_output(prefix + "/online", online_out_, false);
        status.register_output(prefix + "/ready", ready_out_, false);
        status.register_output(prefix + "/enabled", enabled_out_, false);
        status.register_output(prefix + "/needs_rearm", rearm_out_, false);
        status.register_output(prefix + "/error_mask", errors_out_, std::uint32_t{0});
        status.register_output(prefix + "/last_error", last_error_out_, std::uint8_t{0});
        command.register_input(prefix + "/ready", status_dependency_);
    }

    CanIoBoard(
        rmcs_executor::Component& status, rmcs_executor::Component& command,
        const std::string& prefix)
        : CanIoBoard(status, command, prefix, Config{}) {}

    CanIoBoard(const CanIoBoard&) = delete;
    CanIoBoard& operator=(const CanIoBoard&) = delete;
    CanIoBoard(CanIoBoard&&) = delete;
    CanIoBoard& operator=(CanIoBoard&&) = delete;

    ~CanIoBoard() = default;

    void set_logger(const rclcpp::Logger& logger) { logger_ = logger; }

    void set_error_callback(ErrorCallback cb, std::uint32_t remind_interval_ms = 5000) {
        error_cb_ = std::move(cb);
        cfg_.error_remind_interval_ms = remind_interval_ms;
    }

    [[nodiscard]] std::uint32_t error_mask() const noexcept { return active_error_mask_; }
    [[nodiscard]] ErrorCode last_error_code() const noexcept { return last_error_code_; }

    [[nodiscard]] std::uint32_t base_can_id() const noexcept { return base_id_; }
    [[nodiscard]] SyncState sync_state() const noexcept { return sync_state_; }
    [[nodiscard]] std::uint16_t session() const noexcept { return session_; }
    [[nodiscard]] std::uint8_t active_ver() const noexcept { return active_ver_; }
    [[nodiscard]] std::uint8_t pwm_allow_mask() const noexcept { return pwm_allow_mask_; }

    // Only store_status() runs on the transport thread. All other operations
    // (including queue consumers) belong to the executor.
    void set_arm_enabled(bool enable) noexcept {
        if (enable && cfg_.estop)
            return;
        if (cfg_.arm_after_commit != enable || (enable && require_rearm_)) {
            cfg_.arm_after_commit = enable;
            require_rearm_ = false;
            reconfigure();
        }
    }

    void set_estop(bool estop) noexcept {
        if (estop)
            require_rearm_ = true;
        cfg_.estop = estop;
    }

    [[nodiscard]] bool needs_rearm() const noexcept { return require_rearm_; }

    bool request_digital_input(
        Pin pin, const InputConfig& cfg, const std::string& output_name = "") {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= kPinCount)
            return false;

        clear_pin_allocations(idx);
        pin_modes_[idx] = PinMode::kInput;

        std::uint8_t flags = 0;
        if (cfg.invert)
            flags |= 0x01U;
        if (cfg.rising_edge)
            flags |= 0x02U;
        if (cfg.falling_edge)
            flags |= 0x04U;
        if (cfg.capture_timestamp)
            flags |= 0x08U;
        if (cfg.immediate)
            flags |= 0x10U;

        const std::uint8_t period =
            (cfg.period_ms == 0) ? 0U : std::max<std::uint8_t>(5U, cfg.period_ms);

        di_period_[idx] = period;
        pin_items_[idx].push_back(
            ConfigItem{
                .opcode = 0x02,
                .resource = idx,
                .params = {static_cast<std::uint8_t>(cfg.pull), flags, cfg.debounce_ms, period},
            });

        if (status_component_ != nullptr && !output_name.empty() && !di_registered_[idx]) {
            status_component_->register_output(output_name, di_outputs_[idx], false);
            status_component_->register_output(output_name + "/valid", di_valid_out_[idx], false);
            di_registered_[idx] = true;
        }
        mark_dirty();
        return true;
    }

    // For runtime pin allocation, reserve the port before executor pairing.
    void register_digital_output_input(Pin pin, const std::string& name) {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (!command_component_ || name.empty() || idx >= kPinCount || pin == Pin::kPb2)
            throw std::invalid_argument("Invalid do command port");
        if (do_registered_[idx])
            throw std::logic_error("DO input already registered, reconfigure without a name");
        command_component_->register_input(name, do_inputs_[idx], false);
        do_registered_[idx] = true;
    }

    bool request_digital_output(
        Pin pin, const OutputConfig& cfg, const std::string& input_name = "") {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= kPinCount || idx == static_cast<std::uint8_t>(Pin::kPb2))
            return false;

        clear_pin_allocations(idx);
        pin_modes_[idx] = PinMode::kOutput;
        do_mask_ |= static_cast<std::uint16_t>(1U << idx);
        // Named DO is inactive until a producer or explicit digital_write supplies a value.
        if (input_name.empty() && !do_registered_[idx])
            do_valid_ |= static_cast<std::uint16_t>(1U << idx);
        if (cfg.initial_high)
            do_levels_ |= static_cast<std::uint16_t>(1U << idx);
        else
            do_levels_ &= static_cast<std::uint16_t>(~(1U << idx));

        pin_items_[idx].push_back(
            ConfigItem{
                .opcode = 0x03,
                .resource = idx,
                .params = {static_cast<std::uint8_t>(cfg.open_drain ? 1U : 0U), 0, 0, 0},
            });

        if (!input_name.empty() && command_component_ != nullptr && !do_registered_[idx])
            register_digital_output_input(pin, input_name);
        mark_dirty();
        return true;
    }

    // For runtime pin allocation, reserve the port before executor pairing.
    void register_pwm_input(Pin pin, const std::string& name) {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (!command_component_ || name.empty() || idx >= 8)
            throw std::invalid_argument("Invalid pwm command port");
        if (pwm_registered_[idx])
            throw std::logic_error("PWM input already registered, reconfigure without a name");
        command_component_->register_input(name, pwm_inputs_[idx], false);
        pwm_registered_[idx] = true;
    }

    bool request_pwm(Pin pin, const PwmConfig& cfg, const std::string& input_name = "") {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= 8 || ((cfg.min_limit || cfg.max_limit) && cfg.min_limit >= cfg.max_limit))
            return false;

        clear_pin_allocations(idx);
        pin_modes_[idx] = PinMode::kPwm;
        pwm_allow_mask_ |= static_cast<std::uint8_t>(1U << idx);
        pwm_min_[idx] = cfg.min_limit;
        pwm_max_[idx] = cfg.max_limit ? cfg.max_limit : 65535U;

        pin_items_[idx].push_back(
            ConfigItem{
                .opcode = 0x04,
                .resource = idx,
                .params =
                    {
                        static_cast<std::uint8_t>(cfg.unit),
                        static_cast<std::uint8_t>(cfg.inverted ? 1U : 0U),
                        0,
                        0,
                    },
            });

        if (cfg.max_limit > cfg.min_limit) {
            pin_items_[idx].push_back(
                ConfigItem{
                    .opcode = 0x0C,
                    .resource = idx,
                    .params =
                        {
                            static_cast<std::uint8_t>(cfg.min_limit & 0xFFU),
                            static_cast<std::uint8_t>((cfg.min_limit >> 8U) & 0xFFU),
                            static_cast<std::uint8_t>(cfg.max_limit & 0xFFU),
                            static_cast<std::uint8_t>((cfg.max_limit >> 8U) & 0xFFU),
                        },
                });
        }

        if (!input_name.empty() && command_component_ != nullptr && !pwm_registered_[idx])
            register_pwm_input(pin, input_name);
        mark_dirty();
        return true;
    }

    bool request_adc(Pin pin, std::uint8_t period_ms = 20, const std::string& output_name = "") {
        const auto idx = static_cast<std::uint8_t>(pin);
        const auto adc_ch = pin_to_adc_channel(pin);
        if (!adc_ch.has_value())
            return false;

        clear_pin_allocations(idx);
        pin_modes_[idx] = PinMode::kAdc;
        const auto clamped_period = std::clamp<std::uint8_t>(period_ms, 10U, 255U);
        adc_period_[*adc_ch] = clamped_period;

        pin_items_[idx].push_back(
            ConfigItem{
                .opcode = 0x05,
                .resource = idx,
                .params = {clamped_period, 0, 0, 0},
            });

        if (status_component_ != nullptr && !output_name.empty() && !adc_registered_[*adc_ch]) {
            status_component_->register_output(
                output_name, adc_outputs_[*adc_ch], std::uint16_t{0xffff});
            status_component_->register_output(
                output_name + "/valid", adc_valid_out_[*adc_ch], false);
            adc_registered_[*adc_ch] = true;
        }
        mark_dirty();
        return true;
    }

    bool release_pin(Pin pin) {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= kPinCount)
            return false;
        clear_pin_allocations(idx);
        mark_dirty();
        return true;
    }

    bool set_timer_frequency(Timer tim, std::uint32_t freq_hz) {
        const auto t_idx = static_cast<std::size_t>(tim);
        if (t_idx >= 2)
            return false;
        if (freq_hz < 20 || freq_hz > 20000)
            return false;
        timer_freq_hz_[t_idx] = freq_hz;
        for (auto i = 4 * t_idx; i < 4 * t_idx + 4; ++i) {
            if (pwm_valid_ & (1U << i))
                pwm_write(static_cast<Pin>(i), pwm_values_[i]);
        }
        mark_dirty();
        return true;
    }

    bool set_uart_baudrate(std::optional<std::uint32_t> baudrate) {
        if (baudrate && *baudrate != 9600 && *baudrate != 19200 && *baudrate != 38400
            && *baudrate != 57600 && *baudrate != 115200)
            return false;
        uart_baudrate_ = baudrate;
        mark_dirty();
        return true;
    }

    void reconfigure() {
        // The next TX tick starts one transaction from a complete snapshot.
        config_dirty_ = true;
    }

    void digital_write(Pin pin, bool high) noexcept {
        if (require_rearm_)
            return;
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= kPinCount || pin_modes_[idx] != PinMode::kOutput)
            return;
        do_valid_ |= static_cast<std::uint16_t>(1U << idx);
        if (high)
            do_levels_ |= static_cast<std::uint16_t>(1U << idx);
        else
            do_levels_ &= static_cast<std::uint16_t>(~(1U << idx));
    }

    void pwm_write(Pin pin, std::uint16_t value) noexcept {
        if (require_rearm_)
            return;
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= 8 || pin_modes_[idx] != PinMode::kPwm)
            return;
        const auto bit = static_cast<std::uint8_t>(1U << idx);
        const auto period = 1'000'000U;
        const auto hz = timer_freq_hz_[idx / 4].value_or(50);
        const bool too_long =
            pin_items_[idx].front().params[0] != 0 && value > (period + hz / 2) / hz;
        if (too_long || value < pwm_min_[idx] || value > pwm_max_[idx]) {
            pwm_valid_ &= static_cast<std::uint8_t>(~bit);
            pwm_values_[idx] = 0;
            return;
        }
        pwm_values_[idx] = value;
        pwm_valid_ |= bit;
    }

    [[nodiscard]] bool digital_read_logic(Pin pin) const noexcept {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= kPinCount)
            return false;
        return (di_snap_.valid & (1U << idx)) && ((di_snap_.logic >> idx) & 0x01U) != 0U;
    }

    [[nodiscard]] bool digital_read_raw(Pin pin) const noexcept {
        const auto idx = static_cast<std::uint8_t>(pin);
        if (idx >= kPinCount)
            return false;
        return (di_snap_.valid & (1U << idx)) && ((di_snap_.raw >> idx) & 0x01U) != 0U;
    }

    [[nodiscard]] std::uint16_t adc_read(Pin pin) const noexcept {
        const auto ch = pin_to_adc_channel(pin);
        if (!ch.has_value())
            return 0xFFFFU;
        return adc_values_[*ch].load(std::memory_order_relaxed);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // 接收回调（从板卡 can_receive_callback 调用，线程安全）
    // ─────────────────────────────────────────────────────────────────────────
    bool store_status(
        std::uint32_t can_id, std::span<const std::byte> can_data,
        std::int64_t now_ns = steady_now_ns()) {
        if (can_id < base_id_ || can_id >= base_id_ + 16U)
            return false;
        if (can_data.size() != 8) {
            rx_bad_count_.fetch_add(1, std::memory_order_relaxed);
            return true;
        }

        const auto offset = can_id - base_id_;
        const auto raw64 = pack_raw8(can_data);

        auto enqueue = [&](auto& queue) {
            if (!queue.push(raw64))
                ++rx_bad_count_;
        };
        switch (offset) {
        case 8:
            if (!status_rx_.push({raw64, now_ns}))
                ++rx_bad_count_;
            ++rx_408_count_;
            break;
        case 9: enqueue(acks_); break;
        case 10:
            if (!levels_.push({raw64, now_ns}))
                ++rx_bad_count_;
            ++rx_40a_count_;
            break;
        case 11:
            if (!edges_.push(raw64)) {
                ++edge_overflows_;
                ++rx_bad_count_;
            }
            ++rx_40b_count_;
            break;
        case 12:
            if (!adc_rx_.push({raw64, now_ns}))
                ++rx_bad_count_;
            ++rx_40c_count_;
            break;
        case 13: enqueue(uart_rx_); break;
        case 14: enqueue(replies_); break;
        case 15:
            raw_40f_.store(raw64, std::memory_order_relaxed);
            ++rx_40f_count_;
            break;
        default: return false;
        }
        return true;
    }

    void update_status(std::int64_t now_ns = steady_now_ns()) {
        StatusSample sample{};
        while (status_rx_.pop(sample)) {
            raw_408_.store(sample.raw, std::memory_order_relaxed);
            last_408_ns_.store(sample.time, std::memory_order_relaxed);
            const auto r = unpack_raw8(sample.raw);
            last_sys_status_ = {r[0], r[1], r[2], r[3], word(r, 4), r[6], r[7]};
            ++status_generation_;
            if (sync_state_ == SyncState::kReady
                && (!matching_status() || last_sys_status_.timeout()
                    || last_sys_status_.enabled() != arm_requested()))
                feedback_fault_ = true;
        }
        const bool valid = !config_dirty_ && sync_state_ == SyncState::kReady && is_online(now_ns)
                        && matching_status() && !last_sys_status_.timeout() && !feedback_fault_;
        if (!valid)
            invalidate_inputs();
        while (levels_.pop(sample)) {
            const auto r = unpack_raw8(sample.raw);
            if (r[7] != active_ver_
                || !(
                    valid || sync_state_ == SyncState::kWaitFreshStatus
                    || sync_state_ == SyncState::kWaitArm))
                continue;
            raw_40a_.store(sample.raw, std::memory_order_relaxed);
            pending_di_ = {word(r, 0), word(r, 2), word(r, 4), r[6], r[7]};
            di_time_ = sample.time;
        }
        if (valid) {
            di_snap_ = pending_di_;
            const auto group_period = di_group_period();
            for (std::size_t i = 0; i < kPinCount; ++i) {
                if (pin_modes_[i] != PinMode::kInput || expired(now_ns, di_time_, group_period))
                    di_snap_.valid &= static_cast<std::uint16_t>(~(1U << i));
            }
        }
        while (adc_rx_.pop(sample)) {
            const auto r = unpack_raw8(sample.raw);
            if (!valid || r[0] >= adc_time_.size())
                continue;
            adc_time_[r[0]] = sample.time;
            for (unsigned k = 0; k < 3; ++k) {
                const auto ch = 3U * r[0] + k;
                if (ch >= kAdcCount || !adc_period_[ch])
                    continue;
                const auto value = word(r, 2 + 2 * k);
                adc_values_[ch].store(value <= 4095 ? value : 0xffff, std::memory_order_relaxed);
            }
        }
        for (std::size_t ch = 0; ch < kAdcCount; ++ch) {
            if (adc_period_[ch]
                && expired(now_ns, adc_time_[ch / 3], adc_group_period(ch / 3)))
                adc_values_[ch].store(0xffff, std::memory_order_relaxed);
        }

        const auto r40f = unpack_raw8(raw_40f_.load(std::memory_order_relaxed));
        diag_ = DiagnosticStatus{
            .tec = r40f[0],
            .rec = r40f[1],
            .bus_fault_count = r40f[2],
            .event_drop_count = r40f[3],
            .output_drive_mask =
                static_cast<std::uint16_t>(r40f[4] | (static_cast<std::uint16_t>(r40f[5]) << 8U)),
            .uart_fault = r40f[6],
            .last_error = r40f[7],
        };

        if (status_component_ != nullptr) {
            for (std::size_t i = 0; i < kPinCount; ++i) {
                if (di_registered_[i]) {
                    const bool valid = ((di_snap_.valid >> i) & 0x01U) != 0U;
                    const bool logic = ((di_snap_.logic >> i) & 0x01U) != 0U;
                    *di_valid_out_[i] = valid;
                    *di_outputs_[i] = valid && logic;
                }
            }
            for (std::size_t ch = 0; ch < kAdcCount; ++ch) {
                if (adc_registered_[ch]) {
                    const auto v = adc_values_[ch].load(std::memory_order_relaxed);
                    *adc_outputs_[ch] = v;
                    *adc_valid_out_[ch] = v <= 4095;
                }
            }
        }

        evaluate_errors(now_ns);
        if (online_out_.active()) {
            *online_out_ = is_online(now_ns);
            *ready_out_ = valid;
            *enabled_out_ = valid && last_sys_status_.enabled();
            *rearm_out_ = needs_rearm();
            *errors_out_ = error_mask();
            *last_error_out_ = last_sys_status_.last_error;
        }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // 主调度：配置同步、400 心跳、402..405 控制帧、超时重连
    // ─────────────────────────────────────────────────────────────────────────
    template <typename TransmitFn>
    void step_tx(std::int64_t now_ns, TransmitFn&& transmit, bool allow_control_frames = true) {
        // Sample after the controller ran, including the ARM mask on commit.
        read_commands();
        const bool due = now_ns - last_hb_ns_ >= cfg_.heartbeat_period_ms * 1'000'000LL;
        auto halt = [&](SyncState state) {
            inhibit(state);
            transmit(
                base_id_,
                make_400(cfg_.estop ? 2U : 0U, next_sys_seq(), 0, active_ver_, session_, 0));
            last_hb_ns_ = now_ns;
        };
        if (cfg_.estop) {
            acks_.discard();
            if (sync_state_ != SyncState::kStopped || due)
                halt(SyncState::kStopped);
            return;
        }
        if (sync_state_ == SyncState::kOffline) {
            if (!is_online(now_ns) || status_generation_ == barrier_)
                return;
            sync_state_ = SyncState::kIdle;
        }
        if (sync_state_ == SyncState::kStopped)
            sync_state_ = SyncState::kIdle;
        // Heartbeat errors can arrive before the first status after a board reset.
        if (sync_state_ == SyncState::kReady) {
            std::uint64_t raw;
            while (acks_.pop(raw)) {
                const auto r = unpack_raw8(raw);
                if (r[0] == 0x80 && r[4] != 0 && word(r, 6) == session_ && r[3] == active_ver_) {
                    last_409_result_ = r[4];
                    raise_error(ErrorCode::kSessionMismatch, r[4], 0xFF, now_ns);
                    halt(SyncState::kOffline);
                    return;
                }
            }
            if (feedback_fault_ || !is_online(now_ns) || !matching_status()
                || last_sys_status_.timeout()) {
                if (is_online(now_ns) && !matching_status()) {
                    raise_error(
                        ErrorCode::kSessionMismatch, last_sys_status_.active_ver, 0xFF, now_ns);
                }
                halt(SyncState::kOffline);
                return;
            }
        }
        if (config_dirty_ || sync_state_ == SyncState::kIdle) {
            start_new_session(now_ns, transmit);
            return;
        }
        if (sync_state_ == SyncState::kRejected)
            return;
        if (sync_state_ == SyncState::kWaitFreshStatus) {
            if (status_generation_ != barrier_ && is_online(now_ns) && matching_status()
                && last_sys_status_.enabled() == arm_requested() && !last_sys_status_.timeout()) {
                sync_state_ = SyncState::kReady;
                last_ctrl_ns_ = 0;
            } else {
                if (now_ns - wait_started_ns_ >= cfg_.online_timeout_ms * 1'000'000LL)
                    halt(SyncState::kOffline);
                return;
            }
        }
        if (sync_state_ == SyncState::kReady) {
            if (!is_online(now_ns) || !matching_status() || last_sys_status_.timeout()
                || last_sys_status_.enabled() != arm_requested()) {
                halt(SyncState::kOffline);
                return;
            }
            const auto mask = effective_pwm_mask();
            if (due || sent_mask_ != mask)
                send_heartbeat(now_ns, active_ver_, arm_requested(), transmit);
            if (arm_requested() && allow_control_frames
                && now_ns - last_ctrl_ns_ >= cfg_.control_period_ms * 1'000'000LL) {
                last_ctrl_ns_ = now_ns;
                if (do_mask_ & do_valid_)
                    send_402(transmit);
                if (mask & 7U)
                    send_403(transmit);
                if (mask & 0x38U)
                    send_404(transmit);
                if (mask & 0xc0U)
                    send_405(transmit);
            }
            Packet packet{};
            if (arm_requested() && allow_control_frames && now_ns - last_uart_ns_ >= 5'000'000LL
                && uart_tx_.pop(packet)) {
                packet[0] = std::byte{uart_seq_++};
                packet[1] = std::byte{active_ver_};
                transmit(base_id_ + 6, packet);
                last_uart_ns_ = now_ns;
            }
            if (queries_.pop(packet))
                transmit(base_id_ + 7, packet);
            return;
        }
        // A system command owns the system sequence until its ACK. Only 401
        // has its own sequence and may overlap a disabled heartbeat.
        if (check_409_ack(now_ns)) {
            advance_config_fsm(now_ns, transmit);
        } else if (sync_state_ == SyncState::kRejected || sync_state_ == SyncState::kOffline) {
            return;
        } else if (now_ns - inflight_sent_ns_ >= cfg_.ack_timeout_ms * 1'000'000LL) {
            if (++retry_count_ > cfg_.max_retries) {
                raise_error(ErrorCode::kRetryExhausted, retry_count_, 0xFF, now_ns);
                halt(SyncState::kOffline);
                return;
            }
            transmit(inflight_can_id_, inflight_payload_);
            inflight_sent_ns_ = now_ns;
        }
        if (sync_state_ == SyncState::kWaitConfigItem && due)
            send_heartbeat(now_ns, candidate_ver_, false, transmit);
    }

    // 供外部/测试组件查询观测状态
    [[nodiscard]] SystemStatus system_status() const noexcept { return last_sys_status_; }
    [[nodiscard]] DigitalInputSnapshot digital_inputs() const noexcept { return di_snap_; }
    [[nodiscard]] DiagnosticStatus diagnostics() const noexcept { return diag_; }
    [[nodiscard]] std::uint64_t rx_408_count() const noexcept {
        return rx_408_count_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::uint64_t rx_40a_count() const noexcept {
        return rx_40a_count_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::uint64_t rx_40b_count() const noexcept {
        return rx_40b_count_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::uint64_t rx_40c_count() const noexcept {
        return rx_40c_count_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::uint64_t rx_40f_count() const noexcept {
        return rx_40f_count_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::uint64_t rx_bad_count() const noexcept {
        return rx_bad_count_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::int64_t last_408_age_ms(std::int64_t now_ns) const noexcept {
        const auto t = last_408_ns_.load(std::memory_order_relaxed);
        return t > 0 ? (now_ns - t) / 1'000'000LL : -1;
    }
    [[nodiscard]] std::array<std::uint8_t, 8> raw_408() const noexcept {
        return unpack_raw8(raw_408_.load(std::memory_order_relaxed));
    }
    [[nodiscard]] std::array<std::uint8_t, 8> raw_40a() const noexcept {
        return unpack_raw8(raw_40a_.load(std::memory_order_relaxed));
    }
    [[nodiscard]] std::uint8_t last_409_result() const noexcept { return last_409_result_; }
    [[nodiscard]] std::uint8_t last_tx_seq() const noexcept { return sys_seq_; }
    [[nodiscard]] bool is_online(std::int64_t now_ns) const noexcept {
        const auto t = last_408_ns_.load(std::memory_order_relaxed);
        return (t > 0)
            && ((now_ns - t) <= static_cast<std::int64_t>(cfg_.online_timeout_ms) * 1'000'000LL);
    }

    bool pop_edge_event(EdgeEvent& out) noexcept {
        if (sync_state_ != SyncState::kReady || feedback_fault_ || config_dirty_)
            return false;
        std::uint64_t raw;
        while (edges_.pop(raw)) {
            const auto r = unpack_raw8(raw);
            if (r[0] >= kPinCount || r[3] != active_ver_ || !active_ver_
                || pin_modes_[r[0]] != PinMode::kInput)
                continue;
            out = EdgeEvent{
                .pin = r[0],
                .logic_level = (r[1] != 0U),
                .event_seq = r[2],
                .ver = r[3],
                .timestamp_us = static_cast<std::uint32_t>(r[4])
                              | (static_cast<std::uint32_t>(r[5]) << 8U)
                              | (static_cast<std::uint32_t>(r[6]) << 16U)
                              | (static_cast<std::uint32_t>(r[7]) << 24U),
            };
            return true;
        }
        return false;
    }

    [[nodiscard]] std::uint64_t edge_overflows() const noexcept { return edge_overflows_.load(); }
    using Packet = std::array<std::byte, 8>;
    bool uart_transmit(std::span<const std::byte> data) {
        if (!uart_baudrate_ || sync_state_ != SyncState::kReady || !arm_requested() || data.empty()
            || data.size() > 5 || config_dirty_)
            return false;
        Packet p{};
        p[2] = static_cast<std::byte>(data.size());
        std::copy(data.begin(), data.end(), p.begin() + 3);
        return uart_tx_.push(p);
    }
    struct UartFragment {
        std::uint8_t seq, length;
        std::array<std::uint8_t, 6> bytes;
    };
    bool pop_uart(UartFragment& out) {
        std::uint64_t raw;
        if (!uart_rx_.pop(raw))
            return false;
        auto r = unpack_raw8(raw);
        if (!r[1] || r[1] > 6)
            return false;
        out.seq = r[0];
        out.length = r[1];
        std::copy_n(r.begin() + 2, 6, out.bytes.begin());
        return true;
    }
    struct QueryReply {
        std::uint8_t query, seq, resource, version;
        std::uint32_t payload;
    };
    bool request_query(std::uint8_t query, std::uint8_t seq, std::uint8_t resource = 0) {
        if (sync_state_ != SyncState::kReady || config_dirty_ || query < 1 || query > 4
            || (query == 2 && resource >= 2) || ((query == 1 || query == 3) && resource >= 16))
            return false;
        return queries_.push({std::byte{query}, std::byte{seq}, std::byte{resource}});
    }
    bool pop_query_reply(QueryReply& out) {
        std::uint64_t raw;
        while (replies_.pop(raw)) {
            const auto r = unpack_raw8(raw);
            if (r[3] != active_ver_)
                continue;
            out = {r[0], r[1], r[2], r[3], word(r, 4) | (std::uint32_t(word(r, 6)) << 16U)};
            return true;
        }
        return false;
    }

    static std::int64_t steady_now_ns() noexcept {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

private:
    enum class PinMode : std::uint8_t {
        kFree = 0,
        kInput,
        kOutput,
        kPwm,
        kAdc,
    };

    static constexpr std::optional<std::uint8_t> pin_to_adc_channel(Pin pin) noexcept {
        switch (pin) {
        case Pin::kPa0: return 0;
        case Pin::kPa1: return 1;
        case Pin::kPa2: return 2;
        case Pin::kPa3: return 3;
        case Pin::kPa4: return 4;
        case Pin::kPa5: return 5;
        case Pin::kPa6: return 6;
        case Pin::kPa7: return 7;
        case Pin::kPb0: return 8;
        case Pin::kPb1: return 9;
        default: return std::nullopt;
        }
    }

    void clear_pin_allocations(std::uint8_t idx) {
        if (const auto ch = pin_to_adc_channel(static_cast<Pin>(idx))) {
            adc_period_[*ch] = 0;
            adc_values_[*ch].store(0xffff, std::memory_order_relaxed);
        }
        pin_modes_[idx] = PinMode::kFree;
        pin_items_[idx].clear();
        do_valid_ &= static_cast<std::uint16_t>(~(1U << idx));
        do_levels_ &= static_cast<std::uint16_t>(~(1U << idx));
        if (idx < 8) {
            pwm_values_[idx] = 0;
            pwm_valid_ &= static_cast<std::uint8_t>(~(1U << idx));
        }
        do_mask_ &= static_cast<std::uint16_t>(~(1U << idx));
        if (idx < 8)
            pwm_allow_mask_ &= static_cast<std::uint8_t>(~(1U << idx));
    }

    void mark_dirty() noexcept { config_dirty_ = true; }

    void rebuild_config_table() {
        config_items_.clear();
        for (std::size_t t = 0; t < 2; ++t) {
            if (timer_freq_hz_[t].has_value()) {
                const auto f = *timer_freq_hz_[t];
                config_items_.push_back(
                    ConfigItem{
                        .opcode = 0x06,
                        .resource = static_cast<std::uint8_t>(t),
                        .params =
                            {
                                static_cast<std::uint8_t>(f & 0xFFU),
                                static_cast<std::uint8_t>((f >> 8U) & 0xFFU),
                                static_cast<std::uint8_t>((f >> 16U) & 0xFFU),
                                static_cast<std::uint8_t>((f >> 24U) & 0xFFU),
                            },
                    });
            }
        }
        if (uart_baudrate_.has_value()) {
            const auto b = *uart_baudrate_;
            config_items_.push_back(
                ConfigItem{
                    .opcode = 0x08,
                    .resource = 0,
                    .params =
                        {
                            static_cast<std::uint8_t>(b & 0xFFU),
                            static_cast<std::uint8_t>((b >> 8U) & 0xFFU),
                            static_cast<std::uint8_t>((b >> 16U) & 0xFFU),
                            static_cast<std::uint8_t>((b >> 24U) & 0xFFU),
                        },
                });
        }
        for (std::size_t i = 0; i < kPinCount; ++i) {
            for (const auto& item : pin_items_[i]) {
                if (config_items_.size() < kMaxConfigItems)
                    config_items_.push_back(item);
            }
        }
    }

    std::uint8_t next_sys_seq() noexcept {
        sys_seq_ = static_cast<std::uint8_t>(sys_seq_ + 1U);
        return sys_seq_;
    }

    std::uint8_t next_ver() noexcept {
        candidate_ver_ = static_cast<std::uint8_t>(candidate_ver_ + 1U);
        if (candidate_ver_ == 0U)
            candidate_ver_ = 1U;
        return candidate_ver_;
    }

    static std::array<std::byte, 8> make_400(
        std::uint8_t flags, std::uint8_t seq, std::uint8_t op, std::uint8_t ver,
        std::uint16_t session, std::uint8_t arg) noexcept {
        return {
            std::byte{flags},
            std::byte{seq},
            std::byte{op},
            std::byte{ver},
            std::byte{static_cast<std::uint8_t>(session & 0xFFU)},
            std::byte{static_cast<std::uint8_t>((session >> 8U) & 0xFFU)},
            std::byte{arg},
            std::byte{0},
        };
    }

    struct StatusSample {
        std::uint64_t raw;
        std::int64_t time;
    };
    // One callback producer and one executor consumer. Reject new data on overflow.
    template <class T, std::size_t Capacity = 32>
    class Queue {
        std::array<T, Capacity + 1> slots_{};
        std::atomic<std::size_t> head_{0}, tail_{0};

    public:
        bool push(const T& item) noexcept {
            const auto pos = head_.load(std::memory_order_relaxed);
            const auto next = (pos + 1) % slots_.size();
            if (next == tail_.load(std::memory_order_acquire))
                return false;
            slots_[pos] = item;
            head_.store(next, std::memory_order_release);
            return true;
        }
        bool pop(T& out) noexcept {
            const auto pos = tail_.load(std::memory_order_relaxed);
            if (pos == head_.load(std::memory_order_acquire))
                return false;
            out = slots_[pos];
            tail_.store((pos + 1) % slots_.size(), std::memory_order_release);
            return true;
        }
        void discard() noexcept {
            tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
        }
    };
    static std::uint16_t word(const std::array<std::uint8_t, 8>& r, unsigned offset) {
        return static_cast<std::uint16_t>(r[offset] | (r[offset + 1] << 8));
    }
    void read_commands() {
        if (!command_component_)
            return;
        for (std::size_t i = 0; i < kPinCount; ++i) {
            if (do_registered_[i] && do_inputs_[i].ready()) {
                digital_write(static_cast<Pin>(i), *do_inputs_[i]);
            }
        }
        for (std::size_t i = 0; i < 8; ++i) {
            if (pin_modes_[i] == PinMode::kPwm && pwm_registered_[i] && pwm_inputs_[i].ready()) {
                const double v = *pwm_inputs_[i];
                if (std::isfinite(v) && v >= pwm_min_[i] && v <= pwm_max_[i])
                    pwm_write(static_cast<Pin>(i), static_cast<std::uint16_t>(v));
                else {
                    pwm_valid_ &= static_cast<std::uint8_t>(~(1U << i));
                    pwm_values_[i] = 0;
                }
            }
        }
    }

    bool expired(std::int64_t now, std::int64_t received, std::uint8_t period) const {
        const auto ms = std::max(cfg_.feedback_timeout_ms, 3U * period);
        return now - received >= static_cast<std::int64_t>(ms) * 1'000'000;
    }

    std::uint8_t di_group_period() const noexcept {
        std::uint8_t period = 0;
        for (std::size_t i = 0; i < kPinCount; ++i) {
            const auto p = di_period_[i];
            if (pin_modes_[i] == PinMode::kInput && p != 0 && (period == 0 || p < period))
                period = p;
        }
        return period;
    }

    std::uint8_t adc_group_period(std::size_t group) const noexcept {
        std::uint8_t period = 0;
        const auto begin = 3U * group;
        const auto end = std::min(begin + 3U, kAdcCount);
        for (std::size_t ch = begin; ch < end; ++ch) {
            const auto p = adc_period_[ch];
            if (p != 0 && (period == 0 || p < period))
                period = p;
        }
        return period;
    }

    bool arm_requested() const { return cfg_.arm_after_commit && !require_rearm_ && !cfg_.estop; }
    std::uint8_t effective_pwm_mask() const {
        return arm_requested() ? static_cast<std::uint8_t>(pwm_allow_mask_ & pwm_valid_) : 0;
    }
    bool matching_status() const {
        return last_sys_status_.has_session() && last_sys_status_.configured()
            && !last_sys_status_.configuring() && last_sys_status_.session == session_
            && last_sys_status_.active_ver == active_ver_;
    }
    void invalidate_inputs() {
        di_snap_ = {};
        for (auto& sample : adc_values_)
            sample.store(0xffff, std::memory_order_relaxed);
    }
    void clear_feedback() {
        edge_overflow_baseline_ = edge_overflows_.load(std::memory_order_relaxed);
        invalidate_inputs();
        pending_di_ = {};
        levels_.discard();
        edges_.discard();
        adc_rx_.discard();
        uart_rx_.discard();
        uart_tx_.discard();
        queries_.discard();
        replies_.discard();
    }
    void inhibit(SyncState state) {
        sync_state_ = state;
        require_rearm_ = true;
        barrier_ = status_generation_;
        do_valid_ = do_levels_ = pwm_valid_ = 0;
        pwm_values_.fill(0);
        clear_feedback();
    }
    void wait_status(std::int64_t now) {
        clear_error(ErrorCode::kSessionMismatch);
        clear_error(ErrorCode::kRetryExhausted);
        barrier_ = status_generation_;
        wait_started_ns_ = now;
        sync_state_ = SyncState::kWaitFreshStatus;
    }

    static constexpr std::size_t kErrorBitCount = 9;

    static constexpr std::size_t error_bit_index(ErrorCode code) noexcept {
        const auto v = static_cast<std::uint32_t>(code);
        for (std::size_t i = 0; i < kErrorBitCount; ++i) {
            if (v == (1U << i))
                return i;
        }
        return kErrorBitCount;
    }

    void raise_error(
        ErrorCode code, std::uint8_t detail, std::uint8_t resource, std::int64_t now_ns) noexcept {
        const auto bit = static_cast<std::uint32_t>(code);
        const auto idx = error_bit_index(code);
        if (idx >= kErrorBitCount)
            return;
        latched_error_mask_ |= bit;
        error_details_[idx] = detail;
        error_resources_[idx] = resource;
        (void)now_ns;
    }

    void clear_error(ErrorCode code) noexcept {
        latched_error_mask_ &= ~static_cast<std::uint32_t>(code);
    }

    void evaluate_errors(std::int64_t now_ns) {
        const bool seen_board = last_408_ns_.load(std::memory_order_relaxed) > 0;
        const bool online = is_online(now_ns);
        std::uint32_t next_mask = latched_error_mask_;

        if (seen_board && !online) {
            next_mask |= static_cast<std::uint32_t>(ErrorCode::kOffline);
            error_details_[error_bit_index(ErrorCode::kOffline)] = last_sys_status_.last_error;
            error_resources_[error_bit_index(ErrorCode::kOffline)] = 0xFF;
        }
        if (online && last_sys_status_.timeout()) {
            next_mask |= static_cast<std::uint32_t>(ErrorCode::kBoardTimeout);
            error_details_[error_bit_index(ErrorCode::kBoardTimeout)] = last_sys_status_.last_error;
            error_resources_[error_bit_index(ErrorCode::kBoardTimeout)] = 0xFF;
        }
        if (online && last_sys_status_.bus_fault()) {
            next_mask |= static_cast<std::uint32_t>(ErrorCode::kBusFault);
            error_details_[error_bit_index(ErrorCode::kBusFault)] = diag_.bus_fault_count;
            error_resources_[error_bit_index(ErrorCode::kBusFault)] = 0xFF;
        }
        if ((online && last_sys_status_.event_lost())
            || edge_overflows_.load(std::memory_order_relaxed) != edge_overflow_baseline_) {
            next_mask |= static_cast<std::uint32_t>(ErrorCode::kEventLost);
            error_details_[error_bit_index(ErrorCode::kEventLost)] = diag_.event_drop_count;
            error_resources_[error_bit_index(ErrorCode::kEventLost)] = 0xFF;
        }
        if (online && last_sys_status_.uart_error()) {
            next_mask |= static_cast<std::uint32_t>(ErrorCode::kUartError);
            error_details_[error_bit_index(ErrorCode::kUartError)] = diag_.uart_fault;
            error_resources_[error_bit_index(ErrorCode::kUartError)] = 0xFF;
        }
        if (require_rearm_) {
            next_mask |= static_cast<std::uint32_t>(ErrorCode::kNeedRearm);
            error_details_[error_bit_index(ErrorCode::kNeedRearm)] = 0;
            error_resources_[error_bit_index(ErrorCode::kNeedRearm)] = 0xFF;
        }

        const std::int64_t remind_ns =
            static_cast<std::int64_t>(cfg_.error_remind_interval_ms) * 1'000'000LL;

        for (std::size_t i = 0; i < kErrorBitCount; ++i) {
            const std::uint32_t bit = 1U << i;
            const auto code = static_cast<ErrorCode>(bit);
            const bool was_active = (active_error_mask_ & bit) != 0U;
            const bool is_active = (next_mask & bit) != 0U;

            if (is_active && !was_active) {
                ++error_counts_[i];
                error_last_emit_ns_[i] = now_ns;
                last_error_code_ = code;
                if (error_cb_) {
                    error_cb_(
                        ErrorEvent{
                            .code = code,
                            .active = true,
                            .detail = error_details_[i],
                            .resource = error_resources_[i],
                            .count = error_counts_[i],
                            .time_ns = now_ns,
                        });
                }
            } else if (!is_active && was_active) {
                error_last_emit_ns_[i] = now_ns;
                if (error_cb_) {
                    error_cb_(
                        ErrorEvent{
                            .code = code,
                            .active = false,
                            .detail = error_details_[i],
                            .resource = error_resources_[i],
                            .count = error_counts_[i],
                            .time_ns = now_ns,
                        });
                }
            } else if (
                is_active && remind_ns > 0 && (now_ns - error_last_emit_ns_[i]) >= remind_ns) {
                error_last_emit_ns_[i] = now_ns;
                if (error_cb_) {
                    error_cb_(
                        ErrorEvent{
                            .code = code,
                            .active = true,
                            .detail = error_details_[i],
                            .resource = error_resources_[i],
                            .count = error_counts_[i],
                            .time_ns = now_ns,
                        });
                }
            }
        }
        active_error_mask_ = next_mask;
    }

    template <typename TransmitFn>
    void start_new_session(std::int64_t now_ns, TransmitFn&& transmit) {
        if (config_dirty_) {
            rebuild_config_table();
            config_dirty_ = false;
        }
        clear_feedback();
        feedback_fault_ = false;
        acks_.discard();
        active_ver_ = 0;
        retry_count_ = 0;
        session_ = static_cast<std::uint16_t>(session_ + 1U);
        if (session_ == 0)
            session_ = 1;
        if (session_ == last_sys_status_.session && ++session_ == 0)
            session_ = 1;

        const auto seq = next_sys_seq();
        inflight_can_id_ = base_id_ + 0x00U;
        inflight_payload_ = make_400(0x00, seq, 0x01 /* HELLO */, 0x00, session_, 0x00);
        expected_409_opcode_ = 0x81;
        expected_409_seq_ = seq;
        expected_409_resource_ = 0xFF;
        expected_409_ver_ = 0x00;

        sync_state_ = SyncState::kWaitHello;
        transmit(inflight_can_id_, inflight_payload_);
        inflight_sent_ns_ = now_ns;
        last_hb_ns_ = now_ns;
    }

    template <typename TransmitFn>
    void send_begin(std::int64_t now_ns, TransmitFn&& transmit) {
        const auto ver = next_ver();
        const auto seq = next_sys_seq();
        const auto count = static_cast<std::uint8_t>(config_items_.size());
        inflight_can_id_ = base_id_ + 0x00U;
        inflight_payload_ = make_400(0x00, seq, 0x02 /* BEGIN */, ver, session_, count);
        expected_409_opcode_ = 0x82;
        expected_409_seq_ = seq;
        expected_409_resource_ = 0xFF;
        expected_409_ver_ = ver;

        config_index_ = 0;
        retry_count_ = 0;
        sync_state_ = SyncState::kWaitBegin;
        transmit(inflight_can_id_, inflight_payload_);
        inflight_sent_ns_ = now_ns;
    }

    template <typename TransmitFn>
    void send_next_config_item(std::int64_t now_ns, TransmitFn&& transmit) {
        const auto& item = config_items_[config_index_];
        const auto idx_1based = static_cast<std::uint8_t>(config_index_ + 1U);
        inflight_can_id_ = base_id_ + 0x01U;
        inflight_payload_ = {
            std::byte{item.opcode},    std::byte{idx_1based},     std::byte{item.resource},
            std::byte{candidate_ver_}, std::byte{item.params[0]}, std::byte{item.params[1]},
            std::byte{item.params[2]}, std::byte{item.params[3]},
        };
        expected_409_opcode_ = item.opcode;
        expected_409_seq_ = idx_1based;
        expected_409_resource_ = item.resource;
        expected_409_ver_ = candidate_ver_;

        retry_count_ = 0;
        sync_state_ = SyncState::kWaitConfigItem;
        transmit(inflight_can_id_, inflight_payload_);
        inflight_sent_ns_ = now_ns;
    }

    template <typename TransmitFn>
    void send_commit(std::int64_t now_ns, TransmitFn&& transmit) {
        const auto seq = next_sys_seq();
        inflight_can_id_ = base_id_ + 0x00U;
        inflight_payload_ = make_400(0x00, seq, 0x03 /* COMMIT */, candidate_ver_, session_, 0x00);
        expected_409_opcode_ = 0x83;
        expected_409_seq_ = seq;
        expected_409_resource_ = 0xFF;
        expected_409_ver_ = candidate_ver_;

        retry_count_ = 0;
        sync_state_ = SyncState::kWaitCommit;
        transmit(inflight_can_id_, inflight_payload_);
        inflight_sent_ns_ = now_ns;
    }

    template <typename TransmitFn>
    void send_arm(std::int64_t now_ns, TransmitFn&& transmit) {
        const auto seq = next_sys_seq();
        const std::uint8_t flags = 1;
        sent_mask_ = effective_pwm_mask();
        inflight_can_id_ = base_id_ + 0x00U;
        inflight_payload_ = make_400(flags, seq, 0x06 /* ARM */, active_ver_, session_, sent_mask_);
        expected_409_opcode_ = 0x86;
        expected_409_seq_ = seq;
        expected_409_resource_ = 0xFF;
        expected_409_ver_ = active_ver_;

        retry_count_ = 0;
        sync_state_ = SyncState::kWaitArm;
        transmit(inflight_can_id_, inflight_payload_);
        inflight_sent_ns_ = now_ns;
        last_hb_ns_ = now_ns;
    }

    template <typename TransmitFn>
    void send_heartbeat(std::int64_t now_ns, std::uint8_t ver, bool enable, TransmitFn&& transmit) {
        const auto seq = next_sys_seq();
        const std::uint8_t flags =
            static_cast<std::uint8_t>((enable ? 0x01U : 0x00U) | (cfg_.estop ? 0x02U : 0x00U));
        sent_mask_ = enable ? effective_pwm_mask() : 0;
        const auto payload = make_400(flags, seq, 0x00 /* HEARTBEAT */, ver, session_, sent_mask_);
        transmit(base_id_ + 0x00U, payload);
        last_hb_ns_ = now_ns;
    }

    template <typename TransmitFn>
    void send_402(TransmitFn&& transmit) {
        const auto seq = seq_402_++;
        const std::array<std::byte, 8> p{
            std::byte{seq},
            std::byte{active_ver_},
            std::byte{static_cast<std::uint8_t>(do_mask_ & do_valid_ & 0xFFU)},
            std::byte{static_cast<std::uint8_t>(((do_mask_ & do_valid_) >> 8U) & 0xFFU)},
            std::byte{static_cast<std::uint8_t>(do_levels_ & 0xFFU)},
            std::byte{static_cast<std::uint8_t>((do_levels_ >> 8U) & 0xFFU)},
            std::byte{static_cast<std::uint8_t>(session_ & 0xFFU)},
            std::byte{static_cast<std::uint8_t>((session_ >> 8U) & 0xFFU)},
        };
        transmit(base_id_ + 0x02U, p);
    }

    template <typename TransmitFn>
    void send_403(TransmitFn&& transmit) {
        const auto seq = seq_403_++;
        transmit(
            base_id_ + 0x03U,
            encode_pwm_frame(seq, pwm_values_[0], pwm_values_[1], pwm_values_[2]));
    }

    template <typename TransmitFn>
    void send_404(TransmitFn&& transmit) {
        const auto seq = seq_404_++;
        transmit(
            base_id_ + 0x04U,
            encode_pwm_frame(seq, pwm_values_[3], pwm_values_[4], pwm_values_[5]));
    }

    template <typename TransmitFn>
    void send_405(TransmitFn&& transmit) {
        const auto seq = seq_405_++;
        transmit(base_id_ + 0x05U, encode_pwm_frame(seq, pwm_values_[6], pwm_values_[7], 0));
    }

    std::array<std::byte, 8> encode_pwm_frame(
        std::uint8_t seq, std::uint16_t v0, std::uint16_t v1, std::uint16_t v2) const noexcept {
        return {
            std::byte{seq},
            std::byte{active_ver_},
            std::byte{static_cast<std::uint8_t>(v0 & 0xFFU)},
            std::byte{static_cast<std::uint8_t>((v0 >> 8U) & 0xFFU)},
            std::byte{static_cast<std::uint8_t>(v1 & 0xFFU)},
            std::byte{static_cast<std::uint8_t>((v1 >> 8U) & 0xFFU)},
            std::byte{static_cast<std::uint8_t>(v2 & 0xFFU)},
            std::byte{static_cast<std::uint8_t>((v2 >> 8U) & 0xFFU)},
        };
    }

    bool check_409_ack(std::int64_t now_ns) {
        std::uint64_t raw;
        while (acks_.pop(raw)) {
            const auto r = unpack_raw8(raw);
            const auto opcode = r[0];
            const auto idx_seq = r[1];
            const auto resource = r[2];
            const auto ver = r[3];
            const auto result = r[4];
            const auto sess =
                static_cast<std::uint16_t>(r[6] | (static_cast<std::uint16_t>(r[7]) << 8U));

            if (opcode != expected_409_opcode_ || idx_seq != expected_409_seq_
                || resource != expected_409_resource_ || ver != expected_409_ver_
                || sess != session_) {
                continue;
            }
            last_409_result_ = result;
            if (result != 0) {
                RCLCPP_WARN(
                    logger_,
                    "[CanIoBoard node=%u] 409 返回错误: op=0x%02X idx/seq=%u res=%u ver=%u "
                    "result=%u detail=%u",
                    cfg_.node_id, opcode, idx_seq, resource, ver, result, r[5]);
                raise_error(ErrorCode::kConfigRejected, result, resource, now_ns);
                inhibit(
                    result == 5 || result == 6 || result == 8 ? SyncState::kOffline
                                                              : SyncState::kRejected);
                return false;
            }
            clear_error(ErrorCode::kConfigRejected);
            return true;
        }
        return false;
    }

    template <typename TransmitFn>
    void advance_config_fsm(std::int64_t now_ns, TransmitFn&& transmit) {
        switch (sync_state_) {
        case SyncState::kWaitHello: send_begin(now_ns, transmit); break;
        case SyncState::kWaitBegin:
            if (config_items_.empty())
                send_commit(now_ns, transmit);
            else
                send_next_config_item(now_ns, transmit);
            break;
        case SyncState::kWaitConfigItem:
            ++config_index_;
            if (config_index_ >= config_items_.size())
                send_commit(now_ns, transmit);
            else
                send_next_config_item(now_ns, transmit);
            break;
        case SyncState::kWaitCommit:
            active_ver_ = candidate_ver_;
            if (arm_requested())
                send_arm(now_ns, transmit);
            else
                wait_status(now_ns);
            break;
        case SyncState::kWaitArm: wait_status(now_ns); break;
        default: break;
        }
    }

    static std::uint64_t pack_raw8(std::span<const std::byte> data) noexcept {
        std::uint64_t v = 0;
        for (std::size_t i = 0; i < 8 && i < data.size(); ++i)
            v |= static_cast<std::uint64_t>(static_cast<std::uint8_t>(data[i])) << (i * 8U);
        return v;
    }

    static std::array<std::uint8_t, 8> unpack_raw8(std::uint64_t v) noexcept {
        std::array<std::uint8_t, 8> out{};
        for (std::size_t i = 0; i < 8; ++i)
            out[i] = static_cast<std::uint8_t>((v >> (i * 8U)) & 0xFFU);
        return out;
    }

    Config cfg_;
    rmcs_executor::Component* status_component_;
    rmcs_executor::Component* command_component_;
    std::uint32_t base_id_{0x400};
    std::uint16_t session_{0x1234};
    rclcpp::Logger logger_;

    // 配置表状态
    std::array<PinMode, kPinCount> pin_modes_{};
    std::array<std::vector<ConfigItem>, kPinCount> pin_items_{};
    std::array<std::optional<std::uint32_t>, 2> timer_freq_hz_{};
    std::optional<std::uint32_t> uart_baudrate_{};
    std::vector<ConfigItem> config_items_;
    bool config_dirty_{true};

    // 状态机与序号
    SyncState sync_state_{SyncState::kIdle};
    std::uint8_t sys_seq_{0};
    std::uint8_t candidate_ver_{0};
    std::uint8_t active_ver_{0};
    std::size_t config_index_{0};
    std::uint8_t retry_count_{0};
    bool feedback_fault_{};
    bool require_rearm_{};
    std::int64_t di_time_{};
    std::array<std::int64_t, (kAdcCount + 2) / 3> adc_time_{};
    std::array<std::uint8_t, kPinCount> di_period_{};
    std::array<std::uint8_t, kAdcCount> adc_period_{};
    std::uint64_t status_generation_{}, barrier_{};
    std::int64_t wait_started_ns_{}, last_uart_ns_{};
    std::uint8_t pwm_valid_{}, sent_mask_{}, uart_seq_{};
    std::uint16_t do_valid_{};
    std::array<std::uint16_t, 8> pwm_min_{}, pwm_max_{};
    DigitalInputSnapshot pending_di_{};
    Queue<StatusSample> status_rx_, levels_, adc_rx_;
    Queue<std::uint64_t> acks_, uart_rx_, replies_;
    Queue<std::uint64_t, 128> edges_;
    Queue<Packet> uart_tx_, queries_;
    std::atomic<std::uint64_t> edge_overflows_{0};
    std::uint64_t edge_overflow_baseline_{0};

    std::uint32_t inflight_can_id_{0};
    std::array<std::byte, 8> inflight_payload_{};
    std::uint8_t expected_409_opcode_{0};
    std::uint8_t expected_409_seq_{0};
    std::uint8_t expected_409_resource_{0};
    std::uint8_t expected_409_ver_{0};
    std::uint8_t last_409_result_{0};

    std::int64_t inflight_sent_ns_{0};
    std::int64_t last_hb_ns_{0};
    std::int64_t last_ctrl_ns_{0};

    // 控制量
    std::uint16_t do_mask_{0};
    std::uint16_t do_levels_{0};
    std::uint8_t pwm_allow_mask_{0};
    std::array<std::uint16_t, 8> pwm_values_{};
    std::uint8_t seq_402_{0};
    std::uint8_t seq_403_{0};
    std::uint8_t seq_404_{0};
    std::uint8_t seq_405_{0};

    // 线程间原子反馈缓存
    std::atomic<std::uint64_t> raw_408_{0};
    std::atomic<std::uint64_t> raw_40a_{0};
    std::atomic<std::uint64_t> raw_40f_{0};

    std::atomic<std::int64_t> last_408_ns_{0};

    std::atomic<std::uint64_t> rx_408_count_{0};
    std::atomic<std::uint64_t> rx_40a_count_{0};
    std::atomic<std::uint64_t> rx_40b_count_{0};
    std::atomic<std::uint64_t> rx_40c_count_{0};
    std::atomic<std::uint64_t> rx_40f_count_{0};
    std::atomic<std::uint64_t> rx_bad_count_{0};

    std::array<std::atomic<std::uint16_t>, kAdcCount> adc_values_{};

    std::uint32_t active_error_mask_{0};
    std::uint32_t latched_error_mask_{0};
    std::array<std::uint64_t, kErrorBitCount> error_counts_{};
    std::array<std::int64_t, kErrorBitCount> error_last_emit_ns_{};
    std::array<std::uint8_t, kErrorBitCount> error_details_{};
    std::array<std::uint8_t, kErrorBitCount> error_resources_{};
    ErrorCallback error_cb_{};
    ErrorCode last_error_code_{ErrorCode::kNone};

    SystemStatus last_sys_status_{};
    DigitalInputSnapshot di_snap_{};
    DiagnosticStatus diag_{};

    // 可选 rmcs_executor 输出/输入绑定
    using Component = rmcs_executor::Component;
    Component::InputInterface<bool> status_dependency_;
    Component::OutputInterface<bool> online_out_, ready_out_, enabled_out_, rearm_out_;
    Component::OutputInterface<std::uint32_t> errors_out_;
    Component::OutputInterface<std::uint8_t> last_error_out_;
    std::array<Component::OutputInterface<bool>, kPinCount> di_valid_out_{};
    std::array<Component::OutputInterface<bool>, kAdcCount> adc_valid_out_{};
    std::array<bool, kPinCount> di_registered_{};
    std::array<rmcs_executor::Component::OutputInterface<bool>, kPinCount> di_outputs_{};
    std::array<bool, kPinCount> do_registered_{};
    std::array<rmcs_executor::Component::InputInterface<bool>, kPinCount> do_inputs_{};
    std::array<bool, 8> pwm_registered_{};
    std::array<rmcs_executor::Component::InputInterface<double>, 8> pwm_inputs_{};
    std::array<bool, kAdcCount> adc_registered_{};
    std::array<rmcs_executor::Component::OutputInterface<std::uint16_t>, kAdcCount> adc_outputs_{};
};

} // namespace rmcs_core::hardware::device
