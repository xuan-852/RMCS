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

namespace rmcs_core::controller::dart {

// ─────────────────────────────────────────────────────────────────────────────
// FillingNewController
//   新镖架装填双 LK 升降电机的极简执行器（仅两颗 LK 电机，无限位舵机）：
//     - 手动档（左 UP + 右 UP，左摇杆 Y 轴）：双 LK 同速升降；
//     - 自动档（MID+MID 等）：透传上位机下发的 cmd_velocity，输出堵转标志 /dart/filling_lift/stalled；
//     - 断控 / 双下急停：双路输出 NaN（LK 电机零指令）。
// ─────────────────────────────────────────────────────────────────────────────
class FillingNewController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    FillingNewController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/dart/filling_lift/left_motor/velocity", left_velocity_, false);
        register_input("/dart/filling_lift/right_motor/velocity", right_velocity_, false);
        register_input("/dart/filling_lift/left_motor/torque", left_torque_, false);
        register_input("/dart/filling_lift/right_motor/torque", right_torque_, false);

        register_input("/dart/filling_lift/left_motor/cmd_velocity", cmd_left_velocity_, false);
        register_input("/dart/filling_lift/right_motor/cmd_velocity", cmd_right_velocity_, false);

        register_output(
            "/dart/filling_lift/left_motor/control_velocity", left_control_velocity_, kNan);
        register_output(
            "/dart/filling_lift/right_motor/control_velocity", right_control_velocity_, kNan);
        register_output("/dart/filling_lift/stalled", stalled_, false);

        load_parameters();
        manual_.emplace(*this, debug_mode_ ? kManualDebug : kManual);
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
        bind_or(cmd_left_velocity_, kNan, "/dart/filling_lift/left_motor/cmd_velocity");
        bind_or(cmd_right_velocity_, kNan, "/dart/filling_lift/right_motor/cmd_velocity");
        manual_->bind_or_disable();
    }

    void update() override {
        if (manual_->disabled()) {
            *left_control_velocity_ = kNan;
            *right_control_velocity_ = kNan;
            stall_ticks_ = 0;
            *stalled_ = false;
            return;
        }

        double l_vel = *cmd_left_velocity_;
        double r_vel = *cmd_right_velocity_;
        if (manual_->is_manual()) {
            l_vel = r_vel = manual_velocity_sensitivity_ * manual_->value(stick_deadzone_);
        }

        *left_control_velocity_ = l_vel;
        *right_control_velocity_ = r_vel;
        *stalled_ = update_stall_detection(l_vel, r_vel);
    }

private:
    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    template <typename T, typename V>
    void bind_or(InputInterface<T>& interface, V&& value, const char* name) {
        if (interface.ready())
            return;
        interface.make_and_bind_directly(T(std::forward<V>(value)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    void load_parameters() {
        get_parameter_or("debug_mode", debug_mode_, false);
        get_parameter_or("manual_velocity_sensitivity", manual_velocity_sensitivity_, 4.0);
        get_parameter_or("stick_deadzone", stick_deadzone_, 0.05);
        get_parameter_or("stall_velocity_threshold", stall_velocity_threshold_, 0.1);
        get_parameter_or("stall_torque_threshold", stall_torque_threshold_, 0.1);

        int64_t stall_ticks = 150;
        get_parameter_or("stall_confirm_ticks", stall_ticks, int64_t{150});
        stall_confirm_ticks_ = static_cast<int>(std::max<int64_t>(1, stall_ticks));
        stick_deadzone_ = std::clamp(stick_deadzone_, 0.0, 0.5);
    }

    bool update_stall_detection(double cmd_l, double cmd_r) {
        const bool active = (std::isfinite(cmd_l) && std::abs(cmd_l) > 1e-6)
                         || (std::isfinite(cmd_r) && std::abs(cmd_r) > 1e-6);
        if (!active) {
            stall_ticks_ = 0;
            return false;
        }

        const double max_vel = std::max(std::abs(*left_velocity_), std::abs(*right_velocity_));
        const double max_tq = std::max(std::abs(*left_torque_), std::abs(*right_torque_));
        if (max_vel < stall_velocity_threshold_ && max_tq > stall_torque_threshold_) {
            if (stall_ticks_ < stall_confirm_ticks_)
                ++stall_ticks_;
        } else {
            stall_ticks_ = 0;
        }
        return stall_ticks_ >= stall_confirm_ticks_;
    }

    // ── 说明书 ────────────────────────────────────────────────────────────────
    // 左拨杆 UP + 右拨杆 UP → 手动；输入取左摇杆 Y 轴。
    static constexpr ManualBinding kManual{
        .name = "filling",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::UP,
        .side = StickSide::kLeft,
        .axis = StickAxis::kY,
    };

    static constexpr ManualBinding kManualDebug{
        .name = "filling-dbg",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::UP,
        .side = StickSide::kLeft,
        .axis = StickAxis::kY,
    };

    InputInterface<double> left_velocity_;
    InputInterface<double> right_velocity_;
    InputInterface<double> left_torque_;
    InputInterface<double> right_torque_;
    InputInterface<double> cmd_left_velocity_;
    InputInterface<double> cmd_right_velocity_;

    OutputInterface<double> left_control_velocity_;
    OutputInterface<double> right_control_velocity_;
    OutputInterface<bool> stalled_;

    bool debug_mode_{false};
    double manual_velocity_sensitivity_{4.0};
    double stick_deadzone_{0.05};
    double stall_velocity_threshold_{0.1};
    double stall_torque_threshold_{0.1};
    int stall_confirm_ticks_{150};
    int stall_ticks_{0};
    std::optional<ManualInput> manual_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::FillingNewController, rmcs_executor::Component)
