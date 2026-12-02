#include <algorithm>
#include <cstddef>
#include <string_view>
#include <utility>

#include <eigen3/Eigen/Dense>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/dart/manual_dispatch.hpp"

namespace rmcs_core::controller::dart {

// ─────────────────────────────────────────────────────────────────────────────
// ManualDispatcher
//   遥控器统一归一化与广播组件：
//     1. 读取 DR16 拨杆、双摇杆与滚轮，每 tick 广播一次只读快照 /dart/manual/snapshot；
//     2. 启动时遍历 ManualRegistry 打印全车档位占用表，并检查同名/同轴冲突。
//   不包含任何回调或机构指针，完全遵循 RMCS 单向数据流与拓扑排序。
// ─────────────────────────────────────────────────────────────────────────────
class ManualDispatcher
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ManualDispatcher()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/remote/switch/left", switch_left_, false);
        register_input("/remote/switch/right", switch_right_, false);
        register_input("/remote/joystick/left", joystick_left_, false);
        register_input("/remote/joystick/right", joystick_right_, false);
        register_input("/remote/rotary_knob", rotary_knob_, false);

        register_output(kManualSnapshotTopic, snapshot_output_, ManualSnapshot{});
        register_output("/dart/manual/active_count", active_count_, 0.0);
    }

    ManualDispatcher(const ManualDispatcher&) = delete;
    ManualDispatcher& operator=(const ManualDispatcher&) = delete;
    ManualDispatcher(ManualDispatcher&&) = delete;
    ManualDispatcher& operator=(ManualDispatcher&&) = delete;

    ~ManualDispatcher() override = default;

    void before_updating() override {
        bind_or(switch_left_, rmcs_msgs::Switch::UNKNOWN, "/remote/switch/left");
        bind_or(switch_right_, rmcs_msgs::Switch::UNKNOWN, "/remote/switch/right");
        bind_or(joystick_left_, Eigen::Vector2d::Zero(), "/remote/joystick/left");
        bind_or(joystick_right_, Eigen::Vector2d::Zero(), "/remote/joystick/right");
        bind_or(rotary_knob_, 0.0, "/remote/rotary_knob");

        dump_and_audit_registry();
    }

    void update() override {
        const auto left = *switch_left_;
        const auto right = *switch_right_;
        const bool enabled = left != rmcs_msgs::Switch::UNKNOWN
                          && right != rmcs_msgs::Switch::UNKNOWN
                          && !(left == rmcs_msgs::Switch::DOWN && right == rmcs_msgs::Switch::DOWN);

        const ManualSnapshot snapshot{
            .enabled = enabled,
            .left = left,
            .right = right,
            .left_stick = *joystick_left_,
            .right_stick = *joystick_right_,
            .rotary_knob = *rotary_knob_,
        };

        *snapshot_output_ = snapshot;
        *active_count_ = static_cast<double>(std::ranges::count_if(
            ManualRegistry::entries(),
            [&snapshot](const ManualBinding* b) { return is_manual_hit(*b, snapshot); }));
    }

private:
    template <typename T, typename V>
    void bind_or(InputInterface<T>& interface, V&& fallback, const char* name) {
        if (interface.ready())
            return;
        interface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    static bool switches_overlap(const ManualBinding& a, const ManualBinding& b) noexcept {
        return a.any_enabled_switch || b.any_enabled_switch
            || (a.left == b.left && a.right == b.right);
    }

    static bool inputs_conflict(const ManualBinding& a, const ManualBinding& b) noexcept {
        if (a.axis == StickAxis::kRotary || b.axis == StickAxis::kRotary)
            return a.axis == b.axis;
        return a.side == b.side && a.axis == b.axis;
    }

    // 上电打印档位占用表并检查同档位/同输入冲突
    void dump_and_audit_registry() {
        const auto& entries = ManualRegistry::entries();
        RCLCPP_INFO(get_logger(), "[ManualDispatcher] %zu mechanism(s) registered", entries.size());

        for (std::size_t i = 0; i < entries.size(); ++i) {
            const auto& b = *entries[i];
            if (b.axis == StickAxis::kRotary) {
                RCLCPP_INFO(
                    get_logger(), "[ManualDispatcher]   %-10s left=%-4s right=%-4s input=rotary_knob",
                    b.name, b.any_enabled_switch ? "ANY" : switch_name(b.left),
                    b.any_enabled_switch ? "ANY" : switch_name(b.right));
            } else {
                RCLCPP_INFO(
                    get_logger(), "[ManualDispatcher]   %-10s left=%-4s right=%-4s stick=%-5s axis=%s",
                    b.name, b.any_enabled_switch ? "ANY" : switch_name(b.left),
                    b.any_enabled_switch ? "ANY" : switch_name(b.right),
                    b.side == StickSide::kRight ? "right" : "left",
                    b.axis == StickAxis::kY ? "Y" : "X");
            }

            for (std::size_t j = 0; j < i; ++j) {
                const auto& prev = *entries[j];
                if (std::string_view{prev.name} == std::string_view{b.name}) {
                    RCLCPP_WARN(
                        get_logger(), "[ManualDispatcher] duplicate binding name \"%s\"", b.name);
                }
                if (switches_overlap(prev, b) && inputs_conflict(prev, b)) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "[ManualDispatcher] binding conflict: \"%s\" and \"%s\" share the same "
                        "switch & input axis",
                        prev.name, b.name);
                }
            }
        }
    }

    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<double> rotary_knob_;

    OutputInterface<ManualSnapshot> snapshot_output_;
    OutputInterface<double> active_count_;
};

} // namespace rmcs_core::controller::dart

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::dart::ManualDispatcher, rmcs_executor::Component)
