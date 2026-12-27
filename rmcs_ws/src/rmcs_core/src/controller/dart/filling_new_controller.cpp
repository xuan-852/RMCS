#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/dart/manual_dispatch.hpp"

namespace rmcs_core::controller::dart {

// ═════════════════════════════════════════════════════════════════════════════
// FillingNewController（装填薄控制器：只做手控/自动选择与透传，不判限位）
//
//   输入接口：
//     /dart/filling_lift/cmd_velocity   double  上层目标 LK 速度（左右同速，NaN=零电流停）
//     /dart/filling_servo/cmd_value     double  上层挡镖舵机目标 [0,1]（1=挡镖，0=放平）
//
//   输出接口：
//     /dart/filling_lift/{left,right}_motor/control_velocity       double  LK 速度指令
//     /dart/filling_lift/{left,right}_motor/control_torque_limit   double  LK 力矩/电流限幅 N·m
//     /dart/filling_servo/value                                    double  挡镖舵机目标 [0,1]
//
//   限位堵转由 FillingActionComponent 根据 LK 速度/力矩反馈自行判断并下发停车。
//   优先级：手控（左 UP + 右 UP：左摇杆 Y 控 LK 速度，左摇杆 X 往右切放平、否则挡镖）
//           > 自动透传；遥控断联或双下急停时输出 LK NaN 与挡镖位。
// ═════════════════════════════════════════════════════════════════════════════
class FillingNewController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    FillingNewController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/dart/filling_lift/cmd_velocity", cmd_velocity_, false);
        register_input("/dart/filling_servo/cmd_value", cmd_servo_value_, false);

        register_output(
            "/dart/filling_lift/left_motor/control_velocity", left_control_velocity_, kNan);
        register_output(
            "/dart/filling_lift/right_motor/control_velocity", right_control_velocity_, kNan);
        register_output(
            "/dart/filling_lift/left_motor/control_torque_limit", left_torque_limit_, kNan);
        register_output(
            "/dart/filling_lift/right_motor/control_torque_limit", right_torque_limit_, kNan);
        register_output("/dart/filling_servo/value", servo_value_, 1.0);

        manual_velocity_sensitivity_ = get_parameter_or("manual_velocity_sensitivity", 4.0);
        manual_torque_limit_ = std::abs(get_parameter_or("manual_torque_limit", 1.2));
        lift_torque_limit_ = std::abs(get_parameter_or("lift_torque_limit", 1.2));
        stick_deadzone_ = std::clamp(get_parameter_or("stick_deadzone", 0.05), 0.0, 0.5);

        manual_.emplace(*this, kManual);
    }

    FillingNewController(const FillingNewController&) = delete;
    FillingNewController& operator=(const FillingNewController&) = delete;
    FillingNewController(FillingNewController&&) = delete;
    FillingNewController& operator=(FillingNewController&&) = delete;

    ~FillingNewController() override = default;

    void before_updating() override {
        bind_or(cmd_velocity_, kNan, "/dart/filling_lift/cmd_velocity");
        bind_or(cmd_servo_value_, 1.0, "/dart/filling_servo/cmd_value");
        manual_->bind_or_disable();
    }

    void update() override {
        if (manual_->disabled()) {
            *left_control_velocity_ = kNan;
            *right_control_velocity_ = kNan;
            *left_torque_limit_ = lift_torque_limit_;
            *right_torque_limit_ = lift_torque_limit_;
            *servo_value_ = 1.0;
            return;
        }

        double velocity = *cmd_velocity_;
        double torque_limit = lift_torque_limit_;
        double servo_value = *cmd_servo_value_;

        if (manual_->is_manual()) {
            velocity = manual_velocity_sensitivity_ * manual_->value(stick_deadzone_);
            torque_limit = manual_torque_limit_;
            servo_value = manual_->stick().x() > 0.5 ? 0.0 : 1.0;
        }

        *left_control_velocity_ = velocity;
        *right_control_velocity_ = velocity;
        *left_torque_limit_ = torque_limit;
        *right_torque_limit_ = torque_limit;
        *servo_value_ = std::isfinite(servo_value) ? std::clamp(servo_value, 0.0, 1.0) : 1.0;
    }

private:
    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback, const char* name) {
        if (iface.ready())
            return;
        iface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    static constexpr ManualBinding kManual{
        .name = "filling",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::UP,
        .side = StickSide::kLeft,
        .axis = StickAxis::kY,
    };

    InputInterface<double> cmd_velocity_, cmd_servo_value_;
    OutputInterface<double> left_control_velocity_, right_control_velocity_;
    OutputInterface<double> left_torque_limit_, right_torque_limit_;
    OutputInterface<double> servo_value_;

    double manual_velocity_sensitivity_{4.0};
    double manual_torque_limit_{1.2};
    double lift_torque_limit_{1.2};
    double stick_deadzone_{0.05};

    std::optional<ManualInput> manual_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::FillingNewController, rmcs_executor::Component)
