#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <rmcs_executor/component.hpp>

#include "hardware/device/can_io_board.hpp"

namespace rmcs_core::hardware::device {

// 扩展板上的 PWM 舵机封装，接口习惯与 PWMServo 一致：
//   - 对外只暴露一个归一化端口 name_prefix + "/value"（范围 [0, 1]）
//   - 0.0 对应 zero_value_us，1.0 对应 one_value_us
//   - 未绑定或非法输入回退到 safe_value；safe_mode=true 时强制回 safe_value（用于急停/断控）
// 调用方负责先配置好对应定时器频率（例如 TIM2 50Hz），并在命令发送前每周期调用 update()。
class CanIoPwmServo {
public:
    using Board = CanIoBoard;

    CanIoPwmServo(
        Board& board, rmcs_executor::Component& command_component, Board::Pin pin,
        const std::string& name_prefix, double zero_value_us, double one_value_us,
        double safe_value = 1.0, bool required = false)
        : board_(board)
        , pin_(pin)
        , zero_value_us_(zero_value_us)
        , one_value_us_(one_value_us)
        , safe_value_(std::clamp(safe_value, 0.0, 1.0)) {
        Board::PwmConfig cfg;
        cfg.unit = Board::PwmUnit::kMicrosecond;
        cfg.min_limit = 500;
        cfg.max_limit = 2500;
        if (!board_.request_pwm(pin_, cfg))
            throw std::invalid_argument("Invalid CanIoPwmServo pin or config: " + name_prefix);

        command_component.register_input(name_prefix + "/value", value_, required);
        update(true);
    }

    CanIoPwmServo(const CanIoPwmServo&) = delete;
    CanIoPwmServo& operator=(const CanIoPwmServo&) = delete;

    void update(bool safe_mode = false) {
        double v = safe_value_;
        if (!safe_mode && value_.ready() && std::isfinite(*value_))
            v = std::clamp(*value_, 0.0, 1.0);

        const double us = zero_value_us_ + v * (one_value_us_ - zero_value_us_);
        board_.pwm_write(pin_, static_cast<std::uint16_t>(std::lround(us)));
    }

private:
    Board& board_;
    Board::Pin pin_;
    double zero_value_us_;
    double one_value_us_;
    double safe_value_;
    rmcs_executor::Component::InputInterface<double> value_;
};

} // namespace rmcs_core::hardware::device
