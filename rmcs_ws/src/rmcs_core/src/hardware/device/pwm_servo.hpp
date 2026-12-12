#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::hardware::device {

class PWMServo {
public:
    PWMServo(
        rmcs_executor::Component& command_component, const std::string& name, double pwm_cycle_time,
        double min_position_high_time, double max_position_high_time, bool required = true)
        : duty_offset_(
              (min_position_high_time / pwm_cycle_time) * std::numeric_limits<uint16_t>::max())
        , duty_scale_(
              ((max_position_high_time - min_position_high_time) / pwm_cycle_time)
              * std::numeric_limits<uint16_t>::max()) {
        command_component.register_input(name + "/value", value_, required);
    }

    bool ready() const { return value_.ready(); }

    void bind_fallback(double fallback_value) {
        if (!value_.ready())
            value_.make_and_bind_directly(fallback_value);
    }

    constexpr uint16_t generate_duty_cycle() const { return generate_duty_cycle(*value_); }

    constexpr uint16_t generate_duty_cycle(double value) const {
        const double clamped = std::clamp(value, 0.0, 1.0);
        const double duty = duty_offset_ + (clamped * duty_scale_);
        return static_cast<uint16_t>(std::round(duty));
    }

private:
    const double duty_offset_;
    const double duty_scale_;

    rmcs_executor::Component::InputInterface<double> value_;
};

} // namespace rmcs_core::hardware::device