#include <algorithm>
#include <cmath>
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
// YawNewController
//   极简 Yaw 轴手控闭环执行器，配合 YAML 中的两级 PidController（角度外环 + 速度内环）：
//     - 手动档（左 UP + 右 DOWN，右摇杆 Y 轴）：推动摇杆积分更新目标角，松手即锁在当前角闭环保持；
//     - 断控 / 双下急停：同步当前角并输出 NaN，让外环/内环 PID 失能防跳变。
// ─────────────────────────────────────────────────────────────────────────────
class YawNewController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    YawNewController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/predefined/update_rate", update_rate_, false);
        register_input("/dart/yaw_motor/angle", angle_, false);

        register_output("/dart/yaw_motor/control_angle", control_angle_, kNan);
        register_output("/dart/yaw_motor/control_torque_limit", control_torque_limit_, kNan);

        load_parameters();
        manual_.emplace(*this, debug_mode_ ? kManualDebug : kManual);
    }

    YawNewController(const YawNewController&) = delete;
    YawNewController& operator=(const YawNewController&) = delete;
    YawNewController(YawNewController&&) = delete;
    YawNewController& operator=(YawNewController&&) = delete;

    ~YawNewController() override = default;

    void before_updating() override {
        bind_or(angle_, 0.0, "/dart/yaw_motor/angle");
        manual_->bind_or_disable();
    }

    void update() override {
        const double angle = *angle_;
        if (!target_initialized_) {
            target_angle_ = angle;
            target_initialized_ = true;
        }

        if (manual_->disabled()) {
            target_angle_ = angle;
            *control_angle_ = kNan;
            *control_torque_limit_ = kNan;
            return;
        }

        if (manual_->is_manual()) {
            const double stick = manual_->value(stick_deadzone_);
            if (stick != 0.0) {
                const double dt = (update_rate_.ready() && *update_rate_ > 0.0)
                                    ? (1.0 / *update_rate_)
                                    : 0.001;
                target_angle_ += manual_velocity_sensitivity_ * dt * stick;
            }
        }

        *control_angle_ = target_angle_;
        *control_torque_limit_ = yaw_torque_limit_;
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
        get_parameter_or("manual_velocity_sensitivity", manual_velocity_sensitivity_, 5.0);
        get_parameter_or("stick_deadzone", stick_deadzone_, 0.05);
        get_parameter_or("yaw_torque_limit", yaw_torque_limit_, 2.0);
        stick_deadzone_ = std::clamp(stick_deadzone_, 0.0, 0.5);
        yaw_torque_limit_ = std::abs(yaw_torque_limit_);
    }

    // ── 说明书 ────────────────────────────────────────────────────────────────
    // 左拨杆 UP + 右拨杆 DOWN → 手动；输入取右摇杆 Y 轴。
    static constexpr ManualBinding kManual{
        .name = "yaw",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::DOWN,
        .side = StickSide::kRight,
        .axis = StickAxis::kY,
    };

    static constexpr ManualBinding kManualDebug{
        .name = "yaw-dbg",
        .left = rmcs_msgs::Switch::UP,
        .right = rmcs_msgs::Switch::DOWN,
        .side = StickSide::kRight,
        .axis = StickAxis::kY,
    };

    InputInterface<double> update_rate_;
    InputInterface<double> angle_;

    OutputInterface<double> control_angle_;
    OutputInterface<double> control_torque_limit_;

    double target_angle_{0.0};
    bool target_initialized_{false};

    double manual_velocity_sensitivity_{5.0};
    double stick_deadzone_{0.05};
    double yaw_torque_limit_{2.0};
    bool debug_mode_{false};
    std::optional<ManualInput> manual_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::YawNewController, rmcs_executor::Component)
