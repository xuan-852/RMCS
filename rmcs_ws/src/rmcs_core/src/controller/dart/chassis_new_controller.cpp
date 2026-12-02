#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/dart/manual_dispatch.hpp"

namespace rmcs_core::controller::dart {

// ─────────────────────────────────────────────────────────────────────────────
// ChassisNewController
//   Board Pro 新镖架 4z 底座四丝杠电机的极简执行器（不含归零与调平状态机）：
//     - 手动档（左 UP + 右 DOWN，左摇杆 Y 轴）：四腿同速同步升降，与同档 Yaw（右摇杆 Y）互不干扰；
//     - 自动档（MID+MID 等）：透传上位机下发的 cmd_velocity 与 cmd_torque_limit 给 4 路 PidController；
//     - 断控 / 双下急停：四路输出全 NaN。
// ─────────────────────────────────────────────────────────────────────────────
class ChassisNewController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ChassisNewController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            const std::string prefix{kMotorPrefixes[i]};
            register_input(prefix + "/cmd_velocity", cmd_velocities_[i], false);
            register_input(prefix + "/cmd_torque_limit", cmd_torque_limits_[i], false);

            register_output(prefix + "/control_velocity", control_velocities_[i], kNan);
            register_output(prefix + "/control_torque_limit", control_torque_limits_[i], kNan);
        }

        load_parameters();
        manual_.emplace(*this, debug_mode_ ? kManualDebug : kManual);
    }

    ChassisNewController(const ChassisNewController&) = delete;
    ChassisNewController& operator=(const ChassisNewController&) = delete;
    ChassisNewController(ChassisNewController&&) = delete;
    ChassisNewController& operator=(ChassisNewController&&) = delete;

    ~ChassisNewController() override = default;

    void before_updating() override {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            const std::string prefix{kMotorPrefixes[i]};
            bind_or(cmd_velocities_[i], kNan, (prefix + "/cmd_velocity").c_str());
            bind_or(cmd_torque_limits_[i], kNan, (prefix + "/cmd_torque_limit").c_str());
        }
        manual_->bind_or_disable();
    }

    void update() override {
        if (manual_->disabled()) {
            publish_uniform(kNan, kNan);
            return;
        }

        if (manual_->is_manual()) {
            const double vel = manual_velocity_sensitivity_ * manual_->value(stick_deadzone_);
            publish_uniform(vel, manual_torque_limit_);
            return;
        }

        for (std::size_t i = 0; i < kAxisCount; ++i) {
            *control_velocities_[i] = *cmd_velocities_[i];
            *control_torque_limits_[i] = *cmd_torque_limits_[i];
        }
    }

private:
    static constexpr std::size_t kAxisCount = 4;
    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    static constexpr std::array<const char*, kAxisCount> kMotorPrefixes{
        "/dart/chassis/front_left_motor",
        "/dart/chassis/front_right_motor",
        "/dart/chassis/back_left_motor",
        "/dart/chassis/back_right_motor",
    };

    template <typename T, typename V>
    void bind_or(InputInterface<T>& interface, V&& value, const char* name) {
        if (interface.ready())
            return;
        interface.make_and_bind_directly(T(std::forward<V>(value)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    void publish_uniform(double velocity, double torque_limit) {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            *control_velocities_[i] = velocity;
            *control_torque_limits_[i] = torque_limit;
        }
    }

    void load_parameters() {
        get_parameter_or("debug_mode", debug_mode_, false);
        get_parameter_or("manual_velocity_sensitivity", manual_velocity_sensitivity_, 1.0);
        get_parameter_or("manual_torque_limit", manual_torque_limit_, 1.0);
        get_parameter_or("stick_deadzone", stick_deadzone_, 0.05);
        manual_torque_limit_ = std::abs(manual_torque_limit_);
        stick_deadzone_ = std::clamp(stick_deadzone_, 0.0, 0.5);
    }

    // ── 说明书 ────────────────────────────────────────────────────────────────
    // 左拨杆 UP + 右拨杆 DOWN → 手动；输入取左摇杆 Y 轴（同档右摇杆归 Yaw）。
    static constexpr ManualBinding kManual{
        .name = "chassis",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::DOWN,
        .side = StickSide::kLeft,
        .axis = StickAxis::kY,
    };

    static constexpr ManualBinding kManualDebug{
        .name = "chassis-dbg",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::DOWN,
        .side = StickSide::kLeft,
        .axis = StickAxis::kY,
    };

    std::array<InputInterface<double>, kAxisCount> cmd_velocities_;
    std::array<InputInterface<double>, kAxisCount> cmd_torque_limits_;
    std::array<OutputInterface<double>, kAxisCount> control_velocities_;
    std::array<OutputInterface<double>, kAxisCount> control_torque_limits_;

    bool debug_mode_{false};
    double manual_velocity_sensitivity_{1.0};
    double manual_torque_limit_{1.0};
    double stick_deadzone_{0.05};
    std::optional<ManualInput> manual_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::ChassisNewController, rmcs_executor::Component)
