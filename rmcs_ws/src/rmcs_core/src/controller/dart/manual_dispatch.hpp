#pragma once

#include <cmath>
#include <cstdint>
#include <type_traits>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

namespace rmcs_core::controller::dart {

// ─────────────────────────────────────────────────────────────────────────────
// 手动控制单向分发框架（快照广播 + 声明式订阅）
//
//   数据流：ManualDispatcher ──(/dart/manual/snapshot)──▶ 各控制器内的 ManualInput
//   依赖关系完全走 RMCS InputInterface/OutputInterface，拓扑排序自动保证
//   ManualDispatcher 在所有控制器之前执行，YAML 中组件顺序可任意摆放。
//
//   用法：
//     1) 控制器在自己类里声明 static constexpr ManualBinding kManual{...} 说明书；
//     2) 持有一个 std::optional<ManualInput> manual_; 在读完参数后 emplace(*this, kManual)；
//     3) 在 before_updating() 调用 manual_->bind_or_disable()；
//     4) 在 update() 直接读 manual_->disabled() / manual_->is_manual() / manual_->value()。
// ─────────────────────────────────────────────────────────────────────────────

inline constexpr const char* kManualSnapshotTopic = "/dart/manual/snapshot";

enum class StickSide : std::uint8_t { kLeft, kRight };
enum class StickAxis : std::uint8_t { kX, kY, kRotary };

enum class ControlMode : std::uint8_t {
    kDisabled, // 遥控未连接 / UNKNOWN / 双下急停
    kAuto,     // 已使能，当前不归本机构手动
    kManual,   // 已使能，命中本机构手动档位
};

// ManualDispatcher 每 tick 广播的只读遥控快照
struct ManualSnapshot {
    bool enabled{false};
    rmcs_msgs::Switch left{rmcs_msgs::Switch::UNKNOWN};
    rmcs_msgs::Switch right{rmcs_msgs::Switch::UNKNOWN};
    Eigen::Vector2d left_stick{Eigen::Vector2d::Zero()};
    Eigen::Vector2d right_stick{Eigen::Vector2d::Zero()};
    double rotary_knob{0.0};
};

// 纯数据说明书：声明机构名字、触发档位与输入轴
struct ManualBinding {
    const char* name;

    rmcs_msgs::Switch left;   // 要求左拨杆 == 此值才进 kManual
    rmcs_msgs::Switch right;  // 要求右拨杆 == 此值才进 kManual

    StickSide side;
    StickAxis axis;

    // true 时：除 UNKNOWN 和双下急停外的所有已使能档位均可进入 kManual（如全局滚轮）
    bool any_enabled_switch{false};
};

[[nodiscard]] inline bool is_manual_hit(
    const ManualBinding& binding, const ManualSnapshot& snapshot) noexcept {
    if (!snapshot.enabled)
        return false;
    return binding.any_enabled_switch
             ? true
             : (snapshot.left == binding.left && snapshot.right == binding.right);
}

[[nodiscard]] inline ControlMode resolve_mode(
    const ManualBinding& binding, const ManualSnapshot& snapshot) noexcept {
    if (!snapshot.enabled)
        return ControlMode::kDisabled;
    return is_manual_hit(binding, snapshot) ? ControlMode::kManual : ControlMode::kAuto;
}

[[nodiscard]] inline const Eigen::Vector2d& select_stick(
    const ManualBinding& binding, const ManualSnapshot& snapshot) noexcept {
    return binding.side == StickSide::kRight ? snapshot.right_stick : snapshot.left_stick;
}

[[nodiscard]] inline double extract_axis(
    const ManualBinding& binding, const ManualSnapshot& snapshot) noexcept {
    if (binding.axis == StickAxis::kRotary)
        return snapshot.rotary_knob;
    const auto& stick = select_stick(binding, snapshot);
    return binding.axis == StickAxis::kY ? stick.y() : stick.x();
}

// 静态元数据目录：只记录全车有哪些 ManualBinding，供 ManualDispatcher 启动打印与冲突审计
class ManualRegistry {
public:
    static void add(const ManualBinding* binding) { registry().push_back(binding); }

    static const std::vector<const ManualBinding*>& entries() { return registry(); }

private:
    static std::vector<const ManualBinding*>& registry() {
        static std::vector<const ManualBinding*> list;
        return list;
    }
};

// 控制器侧手控输入适配器（参考 pid::SmartInput 写法）：
// 自动向 rmcs_executor 注册 /dart/manual/snapshot 输入边，并登记静态说明书。
class ManualInput {
public:
    template <typename T>
    requires std::is_base_of_v<rmcs_executor::Component, T> && std::is_base_of_v<rclcpp::Node, T>
    ManualInput(T& component, const ManualBinding& binding)
        : binding_(binding)
        , logger_(component.get_logger()) {
        component.register_input(kManualSnapshotTopic, snapshot_, false);
        ManualRegistry::add(&binding_);
    }

    // 禁止传入临时 ManualBinding，防止悬空引用（应传入 static constexpr 说明书）
    template <typename T>
    ManualInput(T&, const ManualBinding&&) = delete;

    ManualInput(const ManualInput&) = delete;
    ManualInput& operator=(const ManualInput&) = delete;
    ManualInput(ManualInput&&) = delete;
    ManualInput& operator=(ManualInput&&) = delete;

    // 若 YAML 未挂载 ManualDispatcher，回退为默认失能快照，保证安全态
    void bind_or_disable() {
        if (snapshot_.ready())
            return;
        snapshot_.make_and_bind_directly(ManualSnapshot{});
        RCLCPP_WARN(
            logger_, "Failed to fetch \"%s\". Defaulting [%s] to kDisabled.", kManualSnapshotTopic,
            binding_.name);
    }

    [[nodiscard]] ControlMode mode() const noexcept { return resolve_mode(binding_, *snapshot_); }
    [[nodiscard]] bool disabled() const noexcept { return mode() == ControlMode::kDisabled; }
    [[nodiscard]] bool is_manual() const noexcept { return mode() == ControlMode::kManual; }
    [[nodiscard]] bool is_auto() const noexcept { return mode() == ControlMode::kAuto; }

    [[nodiscard]] double value(double deadzone = 0.0) const noexcept {
        const double raw = extract_axis(binding_, *snapshot_);
        return std::abs(raw) > deadzone ? raw : 0.0;
    }

    [[nodiscard]] const Eigen::Vector2d& stick() const noexcept {
        return select_stick(binding_, *snapshot_);
    }

    [[nodiscard]] const ManualBinding& binding() const noexcept { return binding_; }

private:
    const ManualBinding& binding_;
    rclcpp::Logger logger_;
    rmcs_executor::Component::InputInterface<ManualSnapshot> snapshot_;
};

inline const char* switch_name(rmcs_msgs::Switch s) {
    switch (s) {
    case rmcs_msgs::Switch::UP: return "UP";
    case rmcs_msgs::Switch::DOWN: return "DOWN";
    case rmcs_msgs::Switch::MIDDLE: return "MID";
    case rmcs_msgs::Switch::UNKNOWN: return "?";
    }
    return "?";
}

} // namespace rmcs_core::controller::dart
