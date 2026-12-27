#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/dart/manual_dispatch.hpp"
#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::dart {

// ─────────────────────────────────────────────────────────────────────────────
// CarriageNewController
//   Board Pro 新镖架弹舱控制器（对接上层目标 + 位置外环 PID）：
//     - 手动档（左 UP + 右 MID，右摇杆 Y 轴）：映射摇杆速度，复位位置外环；
//     - 自动定速（cmd_velocity 为有限值）：透传上位机目标速度（HOME / HOLD），复位位置外环；
//     - 自动定位（cmd_velocity 为 NaN）：基于 encoder_angle 与 cmd_target_encoder 跑位置外环 PID；
//     - 输出永远是有限速度（由速度内环保持当前位置），绝不用 NaN。
//
//   ⚠️ 这条规则只对弹舱自己成立：弹舱是旋转货仓，无重力无弹簧，
//      位置必须由电机保持。同步带不是这样 —— 它是被弹簧顶住的竖直滑台，
//      NaN（零电流）会让滑块回到顶部零点，是它的故障安全态，
//      所以 BeltNewController 会原样透传上位机写的 NaN。
// ─────────────────────────────────────────────────────────────────────────────
class CarriageNewController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    CarriageNewController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/dart/carriage_motor/encoder_angle", encoder_angle_, false);
        register_input("/dart/micro_switch", micro_switch_, false);
        register_input("/dart/micro_switch/valid", micro_switch_valid_, false);
        register_input("/dart/carriage_motor/cmd_velocity", cmd_velocity_, false);
        register_input("/dart/carriage_motor/cmd_target_encoder", cmd_target_encoder_, false);

        register_output("/dart/carriage_motor/control_velocity", control_velocity_, 0.0);

        load_parameters();
        manual_.emplace(*this, debug_mode_ ? kManualDebug : kManual);
    }

    CarriageNewController(const CarriageNewController&) = delete;
    CarriageNewController& operator=(const CarriageNewController&) = delete;
    CarriageNewController(CarriageNewController&&) = delete;
    CarriageNewController& operator=(CarriageNewController&&) = delete;

    ~CarriageNewController() override = default;

    void before_updating() override {
        bind_or(encoder_angle_, int64_t{0}, "/dart/carriage_motor/encoder_angle");
        bind_or(micro_switch_, false, "/dart/micro_switch");
        if (!micro_switch_valid_.ready())
            micro_switch_valid_.make_and_bind_directly(true);
        bind_or(cmd_velocity_, 0.0, "/dart/carriage_motor/cmd_velocity");
        bind_or(cmd_target_encoder_, int64_t{0}, "/dart/carriage_motor/cmd_target_encoder");
        manual_->bind_or_disable();
    }

    void update() override {
        if (manual_->is_manual()) {
            position_pid_.reset();
            *control_velocity_ = compute_manual_velocity();
            return;
        }

        // 自动定速（HOME / HOLD）需允许压住微动开关确认 30ms，不能在此做开关互锁
        const double direct_vel = *cmd_velocity_;
        if (std::isfinite(direct_vel)) {
            position_pid_.reset();
            *control_velocity_ = direct_vel;
            return;
        }

        // carriage_motor_ 配置为 set_reversed()，正速度使 encoder_angle_ 减小，故 error = 当前 - 目标
        // error>0：向微动开关方向（向上，沿用已标定参数）；error<0：远离开关（向下，使用独立参数）
        const int64_t error = *encoder_angle_ - *cmd_target_encoder_;
        const bool going_down = error < 0;
        auto& active_pid = going_down ? position_pid_down_ : position_pid_;
        (going_down ? position_pid_ : position_pid_down_).reset();
        const double pid_vel = active_pid.update(static_cast<double>(error));
        *control_velocity_ = std::isfinite(pid_vel) ? pid_vel : 0.0;
    }

private:
    // 手动正速度向微动开关方向运动：满行程平滑限速至 manual_up_max_velocity_，并在开关触发后禁止继续上顶
    double compute_manual_velocity() const {
        const double raw_vel = manual_velocity_sensitivity_ * manual_->value();
        if (raw_vel <= 0.0)
            return raw_vel;
        if (!*micro_switch_valid_ || *micro_switch_)
            return 0.0;
        const double abs_sens = std::abs(manual_velocity_sensitivity_);
        const double scale = abs_sens > 1e-6 ? std::min(1.0, manual_up_max_velocity_ / abs_sens) : 0.0;
        return raw_vel * scale;
    }
    template <typename T, typename V>
    void bind_or(InputInterface<T>& interface, V&& value, const char* name) {
        if (interface.ready())
            return;
        interface.make_and_bind_directly(T(std::forward<V>(value)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    void load_parameters() {
        debug_mode_ = get_parameter("debug_mode").as_bool();
        debug_torque_limit_unused_ = get_parameter("debug_torque_limit").as_double();
        manual_velocity_sensitivity_ = get_parameter("manual_velocity_sensitivity").as_double();
        get_parameter_or("manual_up_max_velocity", manual_up_max_velocity_, 5.0);
        manual_up_max_velocity_ = std::abs(manual_up_max_velocity_);

        position_pid_ =
            pid::make_pid_calculator(*this, "carriage_position_", 0.005, 0.00025, 0.0);
        if (!has_parameter("carriage_position_integral_min")
            && std::isfinite(position_pid_.integral_max)) {
            position_pid_.integral_min = -std::abs(position_pid_.integral_max);
        }

        double max_vel = 20.0;
        get_parameter_or("carriage_position_max_velocity", max_vel, 20.0);
        max_vel = std::abs(max_vel);
        position_pid_.output_min = -max_vel;
        position_pid_.output_max = max_vel;

        // 向下（远离微动开关）独立参数，默认复用老镖架 carriage_position_*：kp 0.005 / ki 0.00025
        position_pid_down_ =
            pid::make_pid_calculator(*this, "carriage_down_position_", 0.005, 0.00025, 0.0);
        if (!has_parameter("carriage_down_position_integral_min")
            && std::isfinite(position_pid_down_.integral_max)) {
            position_pid_down_.integral_min = -std::abs(position_pid_down_.integral_max);
        }
        double down_max_vel = 20.0;
        get_parameter_or("carriage_down_position_max_velocity", down_max_vel, 20.0);
        down_max_vel = std::abs(down_max_vel);
        position_pid_down_.output_min = -down_max_vel;
        position_pid_down_.output_max = down_max_vel;
    }

    // ── 说明书 ────────────────────────────────────────────────────────────────
    // 左拨杆 UP + 右拨杆 MIDDLE → 手动；输入取右摇杆 Y 轴。
    // 与 belt 同档，左摇杆归 belt、右摇杆归 carriage（可同时操作）。
    static constexpr ManualBinding kManual{
        .name = "carriage",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::MIDDLE,
        .side = StickSide::kRight,
        .axis = StickAxis::kY,
    };

    // 调试档位：同一拨杆组合，保留独立名字便于日志区分
    static constexpr ManualBinding kManualDebug{
        .name = "carriage-dbg",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::MIDDLE,
        .side = StickSide::kRight,
        .axis = StickAxis::kY,
    };

    // 反馈、上位机目标输入与电机速度指令
    InputInterface<int64_t> encoder_angle_;
    InputInterface<bool> micro_switch_;
    InputInterface<bool> micro_switch_valid_;
    InputInterface<double> cmd_velocity_;
    InputInterface<int64_t> cmd_target_encoder_;
    OutputInterface<double> control_velocity_;

    pid::PidCalculator position_pid_{0.005, 0.00025, 0.0};
    pid::PidCalculator position_pid_down_{0.005, 0.00025, 0.0};

    // 手动
    double manual_velocity_sensitivity_{};
    double manual_up_max_velocity_{5.0};
    bool debug_mode_{false};
    double debug_torque_limit_unused_{};
    std::optional<ManualInput> manual_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::CarriageNewController, rmcs_executor::Component)
