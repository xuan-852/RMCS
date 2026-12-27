#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/dart/manual_dispatch.hpp"

namespace rmcs_core::controller::dart {

// ─────────────────────────────────────────────────────────────────────────────
// FillingNewController
//   装填机构薄控制器（两颗 LK MG4005 + 挡镖 PWM 舵机，不含任务流程）：
//     - 手控档：左 UP + 右 UP；左摇杆 Y 控 LK 升降速度，左摇杆 X 往右过阈值切放平位、否则挡镖位；
//     - 自动档：透传上层 cmd_velocity（左/右）与 cmd_torque_limit，输出给 LkMotor；
//       注意 LkMotor 在速度模式下把 control_torque 当作 0xA2 电流限幅使用，而在速度为 NaN 时
//       会把 control_torque 当作纯力矩指令，因此速度写 NaN 时必须同步把 control_torque 写 NaN。
//     - 断控 / 双下急停：两路 LK 输出 NaN（0xA1 零电流且保持反馈），挡镖舵机回挡镖位（机械自分镖兜底）。
// ─────────────────────────────────────────────────────────────────────────────
class FillingNewController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    FillingNewController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , command_component_(
              create_partner_component<CommandComponent>(get_component_name() + "_command")) {
        register_input("/dart/filling_lift/left_motor/velocity", left_velocity_, false);
        register_input("/dart/filling_lift/right_motor/velocity", right_velocity_, false);
        register_input("/dart/filling_lift/left_motor/torque", left_torque_, false);
        register_input("/dart/filling_lift/right_motor/torque", right_torque_, false);

        register_input("/dart/filling_lift/left_motor/cmd_velocity", cmd_left_velocity_, false);
        register_input("/dart/filling_lift/right_motor/cmd_velocity", cmd_right_velocity_, false);
        register_input("/dart/filling_lift/cmd_torque_limit", cmd_torque_limit_, false);
        register_input("/dart/filling_servo/cmd_value", cmd_servo_value_, false);

        command_component_->register_output(
            "/dart/filling_lift/left_motor/control_velocity", left_control_velocity_, kNan);
        command_component_->register_output(
            "/dart/filling_lift/right_motor/control_velocity", right_control_velocity_, kNan);
        command_component_->register_output(
            "/dart/filling_lift/left_motor/control_torque", left_control_torque_, kNan);
        command_component_->register_output(
            "/dart/filling_lift/right_motor/control_torque", right_control_torque_, kNan);
        register_output("/dart/filling_servo/value", servo_value_, 1.0);
        register_output("/dart/filling_lift/stalled", stalled_, false);

        load_parameters();
        manual_.emplace(*this, kManual);
    }

    FillingNewController(const FillingNewController&) = delete;
    FillingNewController& operator=(const FillingNewController&) = delete;
    FillingNewController(FillingNewController&&) = delete;
    FillingNewController& operator=(FillingNewController&&) = delete;

    ~FillingNewController() override = default;

    void before_updating() override {
        bind_or(left_velocity_, 0.0, "/dart/filling_lift/left_motor/velocity");
        bind_or(right_velocity_, 0.0, "/dart/filling_lift/right_motor/velocity");
        bind_or(left_torque_, 0.0, "/dart/filling_lift/left_motor/torque");
        bind_or(right_torque_, 0.0, "/dart/filling_lift/right_motor/torque");
        bind_or(cmd_left_velocity_, 0.0, "/dart/filling_lift/left_motor/cmd_velocity");
        bind_or(cmd_right_velocity_, 0.0, "/dart/filling_lift/right_motor/cmd_velocity");
        bind_or(cmd_torque_limit_, default_torque_limit_, "/dart/filling_lift/cmd_torque_limit");
        bind_or(cmd_servo_value_, 1.0, "/dart/filling_servo/cmd_value");
        manual_->bind_or_disable();
    }

    void update() override {
        if (manual_->disabled()) {
            *left_control_velocity_ = kNan;
            *right_control_velocity_ = kNan;
            *left_control_torque_ = kNan;
            *right_control_torque_ = kNan;
            *servo_value_ = 1.0;
            stall_ticks_ = 0;
            *stalled_ = false;
            return;
        }

        double l_vel = *cmd_left_velocity_;
        double r_vel = *cmd_right_velocity_;
        double torque_limit = std::abs(*cmd_torque_limit_);
        double servo_target = *cmd_servo_value_;

        if (manual_->is_manual()) {
            l_vel = r_vel = manual_velocity_sensitivity_ * manual_->value(stick_deadzone_);
            torque_limit = manual_torque_limit_;
            const double servo_x = manual_->stick().x();
            servo_target = (std::abs(servo_x) > stick_deadzone_ && servo_x > 0.0) ? 0.0 : 1.0;
        }

        servo_target = std::isfinite(servo_target) ? std::clamp(servo_target, 0.0, 1.0) : 1.0;

        write_motor_channel(l_vel, torque_limit, left_control_velocity_, left_control_torque_);
        write_motor_channel(r_vel, torque_limit, right_control_velocity_, right_control_torque_);
        *servo_value_ = servo_target;
        *stalled_ = update_stall_detection(l_vel, r_vel);
    }

private:
    class CommandComponent : public rmcs_executor::Component {
    public:
        void update() override {}
    };

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    template <typename T, typename V>
    void bind_or(InputInterface<T>& interface, V&& value, const char* name) {
        if (interface.ready())
            return;
        interface.make_and_bind_directly(T(std::forward<V>(value)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    static void write_motor_channel(
        double velocity, double torque_limit, OutputInterface<double>& velocity_out,
        OutputInterface<double>& torque_out) {
        if (std::isfinite(velocity)) {
            *velocity_out = velocity;
            *torque_out = std::isfinite(torque_limit) ? std::max(torque_limit, 1e-3) : 1.0;
        } else {
            *velocity_out = kNan;
            *torque_out = kNan;
        }
    }

    bool update_stall_detection(double cmd_l, double cmd_r) {
        const bool active = (std::isfinite(cmd_l) && std::abs(cmd_l) > 1e-3)
                         || (std::isfinite(cmd_r) && std::abs(cmd_r) > 1e-3);
        if (!active) {
            stall_ticks_ = 0;
            return false;
        }

        const double l_v = std::abs(*left_velocity_);
        const double r_v = std::abs(*right_velocity_);
        const double l_t = std::abs(*left_torque_);
        const double r_t = std::abs(*right_torque_);
        const bool l_stall = l_v < stall_velocity_threshold_ && l_t > stall_torque_threshold_;
        const bool r_stall = r_v < stall_velocity_threshold_ && r_t > stall_torque_threshold_;

        stall_ticks_ = (l_stall || r_stall) ? (stall_ticks_ + 1) : 0;
        return stall_ticks_ >= stall_confirm_ticks_;
    }

    void load_parameters() {
        manual_velocity_sensitivity_ = get_parameter_or("manual_velocity_sensitivity", 4.0);
        manual_torque_limit_ = std::abs(get_parameter_or("manual_torque_limit", 1.2));
        default_torque_limit_ = std::abs(get_parameter_or("default_torque_limit", 1.2));
        stick_deadzone_ = std::clamp(get_parameter_or("stick_deadzone", 0.05), 0.0, 0.5);
        stall_velocity_threshold_ = get_parameter_or("stall_velocity_threshold", 0.1);
        stall_torque_threshold_ = get_parameter_or("stall_torque_threshold", 0.2);
        int64_t confirm_ticks = 100;
        get_parameter_or("stall_confirm_ticks", confirm_ticks, int64_t{100});
        stall_confirm_ticks_ = static_cast<int>(std::max<int64_t>(1, confirm_ticks));
    }

    static constexpr ManualBinding kManual{
        .name = "filling",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::UP,
        .side = StickSide::kLeft,
        .axis = StickAxis::kY,
    };

    std::shared_ptr<CommandComponent> command_component_;

    InputInterface<double> left_velocity_;
    InputInterface<double> right_velocity_;
    InputInterface<double> left_torque_;
    InputInterface<double> right_torque_;
    InputInterface<double> cmd_left_velocity_;
    InputInterface<double> cmd_right_velocity_;
    InputInterface<double> cmd_torque_limit_;
    InputInterface<double> cmd_servo_value_;

    OutputInterface<double> left_control_velocity_;
    OutputInterface<double> right_control_velocity_;
    OutputInterface<double> left_control_torque_;
    OutputInterface<double> right_control_torque_;
    OutputInterface<double> servo_value_;
    OutputInterface<bool> stalled_;

    double manual_velocity_sensitivity_{4.0};
    double manual_torque_limit_{1.2};
    double default_torque_limit_{1.2};
    double stick_deadzone_{0.05};
    double stall_velocity_threshold_{0.1};
    double stall_torque_threshold_{0.2};
    int stall_confirm_ticks_{100};
    int stall_ticks_{0};

    std::optional<ManualInput> manual_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::FillingNewController, rmcs_executor::Component)
