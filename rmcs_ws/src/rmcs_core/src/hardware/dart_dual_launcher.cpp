#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "hardware/device/bmi088.hpp"
#include "hardware/device/can_io_board.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/remote_control.hpp"

#include <librmcs/board/c_board.hpp>
#include <librmcs/board/rmcs_board_lite.hpp>
#include <librmcs/data/datas.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::hardware {

// ═════════════════════════════════════════════════════════════════════════════
// DartDualLauncher（C 板 + RMCS Board Lite 双板硬件组件）
//
// 对上层暴露与 DartNewLauncher 一致的 /dart/... 黑板接口（电机、微动、IMU、遥控、舵机），
// 另提供 Filling LK 双电机与微动 /valid 端口。改物理接线时只需修改本文件中的固定常量后重编：
//   build-rmcs --packages-select rmcs_core
//
// 固定物理接线表（按连接器脚号/方焊盘 1 脚复核）：
//   1) C 板 CAN1（Spec::kCans.kCan1，0x200 组，DJI M3508）：
//        ID1=back_left, ID2=belt_left, ID3=belt_right(reversed), ID4=back_right
//   2) C 板 CAN2（CBoardBridge::kLkBus = Spec::kCans.kCan2，LK MG4005Ei10，1Mbps）：
//        左 LK CAN ID = 0x141，右 LK CAN ID = 0x145（ID 不改；初始化自动发 0x88 启动帧）
//   3) Lite CAN0（LiteBoardBridge::kMotorBus = Spec::kCans.kCan0，0x200 组，DJI M3508）：
//        ID1=yaw, ID2=carriage(reversed), ID3=front_left, ID4=front_right
//   4) CAN IO 扩展板接在 Lite CAN1（LiteBoardBridge::kIoBoardBus = Spec::kCans.kCan1）：
//        V2 协议 node_id=0（CAN ID 0x400~0x40F，1Mbps，与本板电机 CAN ID 无重叠）
//        - PA0 (Pin 0) = 扳机 PWM 舵机：
//            信号 H7 的 1 脚 / 电源 H8(PO3) 的 1 脚 / 地 H9 的 1 脚（电压极性先万用表实测）
//            上层仍读 TriggerNewController 的 /dart/trigger_servo/value（0=释放, 1=锁止），
//            映射到 hardware.trigger_servo_free_us / trigger_servo_lock_us。
//        - PA1 (Pin 1) = Filling 挡镖 PWM 舵机：
//            信号 H7 的 2 脚 / 电源 H8(PO3) 的 2 脚 / 地 H9 的 2 脚
//            上层读 /dart/filling_servo/value（1=挡镖位, 0=放平位），
//            映射到 hardware.filling_servo_block_us / filling_servo_release_us。
//        - 5 路微动（全部上拉、按下低电平取反、3ms 消抖、10ms 周期上报，带 /valid）：
//            H10.1 PB14 (Pin 9)  → /dart/micro_switch                                  （弹舱微动）
//            H10.2 PB15 (Pin 10) → /dart/chassis/front_left_motor/bottom_limit_switch  （前左底部）
//            H10.3 PB6  (Pin 11) → /dart/chassis/front_right_motor/bottom_limit_switch （前右底部）
//            H10.4 PB13 (Pin 12) → /dart/chassis/back_left_motor/bottom_limit_switch   （后左底部）
//            H10.5 PB7  (Pin 13) → /dart/chassis/back_right_motor/bottom_limit_switch  （后右底部）
//        微动顺序如需调整，改 LauncherDevices::kSwitchPins / kSwitchNames 两处固定数组即可。
//   5) DR16 与 IMU 来源仍由 dr16_source / imu_source 参数选择（dr16 默认 c_board，imu 默认 lite_board）。
//      扩展板与两颗 LK 均独占独立 CAN 总线，彼此与 DJI 电机 CAN 总线隔离。
// ═════════════════════════════════════════════════════════════════════════════
class DartDualLauncher
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    DartDualLauncher()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
        , command_component_(
              create_partner_component<CommandComponent>(get_component_name() + "_command", *this))
        , config_(load_config())
        , devices_(*this, *command_component_, config_)
        , c_board_(std::make_unique<CBoardBridge>(devices_, config_))
        , lite_board_(std::make_unique<LiteBoardBridge>(devices_, config_)) {
        RCLCPP_INFO(
            get_logger(),
            "[DartDualLauncher] ready (c_board=\"%s\", lite_board=\"%s\", dr16=%s, imu=%s | "
            "IoBoard on Lite CAN1: servo PA0/PA1, switches H10.1~5 | LK MG4005 on C CAN2: 0x141/0x145)",
            config_.board_serial_c_board.c_str(), config_.board_serial_lite_board.c_str(),
            source_name(config_.dr16_source), source_name(config_.imu_source));
    }

    DartDualLauncher(const DartDualLauncher&) = delete;
    DartDualLauncher& operator=(const DartDualLauncher&) = delete;
    DartDualLauncher(DartDualLauncher&&) = delete;
    DartDualLauncher& operator=(DartDualLauncher&&) = delete;

    ~DartDualLauncher() override {
        lite_board_.reset();
        c_board_.reset();
    }

    void update() override { devices_.update(); }

private:
    enum class BoardSource : std::uint8_t { kCBoard, kLiteBoard };

    static constexpr std::size_t kChassisAxisCount = 4;
    static constexpr std::size_t kFrontLeft = 0;
    static constexpr std::size_t kFrontRight = 1;
    static constexpr std::size_t kBackLeft = 2;
    static constexpr std::size_t kBackRight = 3;

    static constexpr std::array<const char*, kChassisAxisCount> kChassisPrefixes{
        "/dart/chassis/front_left_motor",
        "/dart/chassis/front_right_motor",
        "/dart/chassis/back_left_motor",
        "/dart/chassis/back_right_motor",
    };

    struct LauncherConfig {
        std::string board_serial_c_board;
        std::string board_serial_lite_board;
        BoardSource dr16_source{BoardSource::kCBoard};
        BoardSource imu_source{BoardSource::kLiteBoard};
        bool imu_swap_axes{false};
        double imu_pitch_sign{1.0};
        double imu_roll_sign{1.0};
        double servo_free_ms{1.97};
        double servo_lock_ms{2.06};
        double filling_block_ms{2.0};
        double filling_release_ms{1.5};
    };

    class CommandComponent : public rmcs_executor::Component {
    public:
        explicit CommandComponent(DartDualLauncher& owner)
            : owner_(owner) {}

        void before_updating() override { owner_.command_before_updating(); }
        void update() override { owner_.command_update(); }

    private:
        DartDualLauncher& owner_;
    };

    struct LauncherDevices {
        using IoBoard = device::CanIoBoard;
        using Pin = IoBoard::Pin;

        // 挡镖/扳机 PWM 舵机扩展板引脚写死（同属 TIM2，共用 50Hz）
        static constexpr Pin kTriggerServoPin = Pin::kPa0;
        static constexpr Pin kFillingServoPin = Pin::kPa1;

        // 微动扩展板引脚顺序与端口写死（与顶部接线表一致）
        static constexpr std::array<Pin, 5> kSwitchPins{
            Pin::kPb14, // H10.1 (Pin 9)
            Pin::kPb15, // H10.2 (Pin 10)
            Pin::kPb6,  // H10.3 (Pin 11)
            Pin::kPb13, // H10.4 (Pin 12)
            Pin::kPb7,  // H10.5 (Pin 13)
        };
        static constexpr std::array<const char*, 5> kSwitchPorts{
            "/dart/micro_switch",
            "/dart/chassis/front_left_motor/bottom_limit_switch",
            "/dart/chassis/front_right_motor/bottom_limit_switch",
            "/dart/chassis/back_left_motor/bottom_limit_switch",
            "/dart/chassis/back_right_motor/bottom_limit_switch",
        };

        LauncherDevices(
            DartDualLauncher& launcher, rmcs_executor::Component& command,
            const LauncherConfig& config)
            : logger_(launcher.get_logger())
            , config_(config)
            , imu_(1000.0, 0.2, 0.0)
            , chassis_motors_{
                  device::DjiMotor{launcher, command, kChassisPrefixes[kFrontLeft]},
                  device::DjiMotor{launcher, command, kChassisPrefixes[kFrontRight]},
                  device::DjiMotor{launcher, command, kChassisPrefixes[kBackLeft]},
                  device::DjiMotor{launcher, command, kChassisPrefixes[kBackRight]},
              }
            , carriage_motor_(launcher, command, "/dart/carriage_motor")
            , belt_left_motor_(launcher, command, "/dart/belt/left_motor")
            , belt_right_motor_(launcher, command, "/dart/belt/right_motor")
            , yaw_motor_(launcher, command, "/dart/yaw_motor")
            , filling_lift_motors_{
                  device::LkMotor{launcher, command, "/dart/filling_lift/left_motor"},
                  device::LkMotor{launcher, command, "/dart/filling_lift/right_motor"},
              }
            , remote_control_(launcher)
            , io_board_(launcher, command, "/dart/io", make_io_config()) {

            launcher.register_output("/dart/micro_switch/observed", micro_switch_observed_, 0.0);
            for (std::size_t i = 0; i < kChassisAxisCount; ++i) {
                launcher.register_output(
                    std::string{kChassisPrefixes[i]} + "/bottom_limit_observed",
                    chassis_limit_observed_[i], 0.0);
            }
            launcher.register_output("/dart/chassis/imu/pitch", chassis_imu_pitch_, 0.0);
            launcher.register_output("/dart/chassis/imu/roll", chassis_imu_roll_, 0.0);
            launcher.register_output("/dart/chassis/imu/pitch_rate", chassis_imu_pitch_rate_, 0.0);
            launcher.register_output("/dart/chassis/imu/roll_rate", chassis_imu_roll_rate_, 0.0);

            launcher.register_output("/dart/remote/switch_left", remote_switch_left_, 0.0);
            launcher.register_output("/dart/remote/switch_right", remote_switch_right_, 0.0);
            launcher.register_output("/dart/remote/valid", remote_valid_, 0.0);
            launcher.register_output("/dart/carriage_motor/applied_torque", applied_torque_, 0.0);

            command.register_input("/dart/trigger_servo/value", trigger_servo_value_, false);
            command.register_input("/dart/filling_servo/value", filling_servo_value_, false);

            configure_motors();
            configure_io_board(launcher);
            remote_control_.register_dr16(&dr16_);
        }

        static IoBoard::Config make_io_config() {
            IoBoard::Config cfg;
            cfg.node_id = 0;
            cfg.heartbeat_period_ms = 10;
            cfg.control_period_ms = 10;
            cfg.ack_timeout_ms = 50;
            cfg.online_timeout_ms = 300;
            cfg.feedback_timeout_ms = 300;
            cfg.arm_after_commit = true;
            return cfg;
        }

        void configure_io_board(rclcpp::Node& node) {
            (void)node;
            if (!io_board_.set_timer_frequency(IoBoard::Timer::kTim2, 50))
                throw std::runtime_error("Failed to configure IoBoard TIM2 50Hz");

            const IoBoard::PwmConfig servo_pwm{
                .unit = IoBoard::PwmUnit::kMicrosecond,
                .inverted = false,
                .min_limit = 500,
                .max_limit = 2500,
            };
            // 不带命名输入口注册 PWM，由硬件命令阶段直接 pwm_write，零延迟且不占用黑板端口
            if (!io_board_.request_pwm(kTriggerServoPin, servo_pwm)
                || !io_board_.request_pwm(kFillingServoPin, servo_pwm))
                throw std::runtime_error("Failed to configure IoBoard servo PWM pins");

            const IoBoard::InputConfig sw_cfg{
                .pull = librmcs::data::GpioPull::kUp,
                .invert = true,
                .rising_edge = true,
                .falling_edge = true,
                .capture_timestamp = false,
                .immediate = false,
                .debounce_ms = 3,
                .period_ms = 10,
            };
            for (std::size_t i = 0; i < kSwitchPins.size(); ++i) {
                if (!io_board_.request_digital_input(kSwitchPins[i], sw_cfg, kSwitchPorts[i]))
                    throw std::runtime_error(std::string{"Failed to configure switch pin "} + kSwitchPorts[i]);
            }

            // 上电未使能前先预装安全脉宽（锁扳机 + 挡镖），首次 ARM 即输出安全值
            io_board_.pwm_write(kTriggerServoPin, pulse_us_from_ms(config_.servo_lock_ms));
            io_board_.pwm_write(kFillingServoPin, pulse_us_from_ms(config_.filling_block_ms));
        }

        static std::uint16_t pulse_us_from_ms(double ms) {
            return static_cast<std::uint16_t>(std::lround(std::clamp(ms, 0.5, 2.5) * 1000.0));
        }

        void bind_optional_command_inputs() {
            if (!trigger_servo_value_.ready())
                trigger_servo_value_.make_and_bind_directly(1.0);
            if (!filling_servo_value_.ready())
                filling_servo_value_.make_and_bind_directly(1.0);
        }

        void update() {
            imu_.update_status();
            publish_imu_attitude();

            for (std::size_t i = 0; i < kChassisAxisCount; ++i)
                chassis_motors_[i].update_status();

            dr16_.update_status();
            remote_control_.update();
            update_motor_enable();

            carriage_motor_.update_status();
            belt_left_motor_.update_status();
            belt_right_motor_.update_status();
            yaw_motor_.update_status();
            for (auto& motor : filling_lift_motors_)
                motor.update_status();

            // 先刷新 CanIoBoard 输入与板级状态（内部会写注册的 /dart 开关与 /valid 端口）
            io_board_.update_status(IoBoard::steady_now_ns());

            *micro_switch_observed_ =
                io_board_.digital_read_logic(kSwitchPins[0]) ? 1.0 : 0.0;
            for (std::size_t i = 0; i < kChassisAxisCount; ++i)
                *chassis_limit_observed_[i] =
                    io_board_.digital_read_logic(kSwitchPins[i + 1]) ? 1.0 : 0.0;

            // 断线重连后扩展板默认停在只读 READY：仅在遥控已使能且非双下急停时自动重新 ARM；
            // 重新 ARM 前业务/默认目标已是锁扳机、挡镖安全脉宽。
            if (io_board_.needs_rearm() && !motor_disabled_
                && io_board_.sync_state() == IoBoard::SyncState::kReady) {
                io_board_.set_arm_enabled(true);
            }

            *remote_switch_left_ = static_cast<double>(dr16_.switch_left());
            *remote_switch_right_ = static_cast<double>(dr16_.switch_right());
            *remote_valid_ = dr16_.valid() ? 1.0 : 0.0;
        }

        void before_command_transmit() {
            *applied_torque_ = carriage_motor_.control_torque();

            const double trig_val =
                (trigger_servo_value_.ready() && std::isfinite(*trigger_servo_value_))
                    ? std::clamp(*trigger_servo_value_, 0.0, 1.0)
                    : 1.0;
            const double trig_ms = motor_disabled_ ? config_.servo_lock_ms
                                                   : config_.servo_free_ms
                                                         + trig_val
                                                               * (config_.servo_lock_ms
                                                                  - config_.servo_free_ms);
            io_board_.pwm_write(kTriggerServoPin, pulse_us_from_ms(trig_ms));

            const double fill_val =
                (filling_servo_value_.ready() && std::isfinite(*filling_servo_value_))
                    ? std::clamp(*filling_servo_value_, 0.0, 1.0)
                    : 1.0;
            const double fill_ms =
                motor_disabled_ ? config_.filling_block_ms
                                : config_.filling_release_ms
                                      + fill_val * (config_.filling_block_ms - config_.filling_release_ms);
            io_board_.pwm_write(kFillingServoPin, pulse_us_from_ms(fill_ms));
        }

        [[nodiscard]] device::CanPacket8::Quarter
            motor_command(const device::DjiMotor& motor) const {
            constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
            return motor_disabled_ ? motor.generate_command(kNan) : motor.generate_command();
        }

        rclcpp::Logger logger_;
        const LauncherConfig& config_;

        device::Bmi088 imu_;
        std::array<device::DjiMotor, kChassisAxisCount> chassis_motors_;
        device::DjiMotor carriage_motor_;
        device::DjiMotor belt_left_motor_;
        device::DjiMotor belt_right_motor_;
        device::DjiMotor yaw_motor_;
        std::array<device::LkMotor, 2> filling_lift_motors_;
        device::Dr16 dr16_;
        device::RemoteControl remote_control_;

        IoBoard io_board_;

        OutputInterface<double> micro_switch_observed_;
        std::array<OutputInterface<double>, kChassisAxisCount> chassis_limit_observed_;
        OutputInterface<double> chassis_imu_pitch_;
        OutputInterface<double> chassis_imu_roll_;
        OutputInterface<double> chassis_imu_pitch_rate_;
        OutputInterface<double> chassis_imu_roll_rate_;
        OutputInterface<double> remote_switch_left_;
        OutputInterface<double> remote_switch_right_;
        OutputInterface<double> remote_valid_;
        OutputInterface<double> applied_torque_;

        InputInterface<double> trigger_servo_value_;
        InputInterface<double> filling_servo_value_;

        bool motor_disabled_{true};

    private:
        void configure_motors() {
            // C 板 CAN1: ID1=back_left, ID2=belt_left, ID3=belt_right(reversed), ID4=back_right
            chassis_motors_[kBackLeft].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());
            belt_left_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());
            belt_right_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .set_reversed()
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());
            chassis_motors_[kBackRight].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());

            // Lite 板 CAN0: ID1=yaw, ID2=carriage(reversed), ID3=front_left, ID4=front_right
            yaw_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());
            carriage_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());
            chassis_motors_[kFrontLeft].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());
            chassis_motors_[kFrontRight].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());

            // C 板 CAN2：两颗 LK MG4005Ei10（左 0x141 反向，右 0x145 正向，多圈角度开启）
            filling_lift_motors_[0].configure(
                device::LkMotor::Config{device::LkMotor::Type::kMG4005Ei10}
                    .set_reversed()
                    .enable_multi_turn_angle());
            filling_lift_motors_[1].configure(
                device::LkMotor::Config{device::LkMotor::Type::kMG4005Ei10}
                    .enable_multi_turn_angle());
        }

        void publish_imu_attitude() {
            const double q0 = imu_.q0();
            const double q1 = imu_.q1();
            const double q2 = imu_.q2();
            const double q3 = imu_.q3();

            const double sin_pitch = std::clamp(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0);
            const double std_pitch = std::asin(sin_pitch);
            const double std_roll =
                std::atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2));
            const double std_pitch_rate = imu_.gy();
            const double std_roll_rate = imu_.gx();

            const double raw_pitch = config_.imu_swap_axes ? std_roll : std_pitch;
            const double raw_roll = config_.imu_swap_axes ? std_pitch : std_roll;
            const double raw_pitch_rate = config_.imu_swap_axes ? std_roll_rate : std_pitch_rate;
            const double raw_roll_rate = config_.imu_swap_axes ? std_pitch_rate : std_roll_rate;

            *chassis_imu_pitch_ = config_.imu_pitch_sign * raw_pitch;
            *chassis_imu_roll_ = config_.imu_roll_sign * raw_roll;
            *chassis_imu_pitch_rate_ = config_.imu_pitch_sign * raw_pitch_rate;
            *chassis_imu_roll_rate_ = config_.imu_roll_sign * raw_roll_rate;
        }

        void update_motor_enable() {
            const auto left = dr16_.switch_left();
            const auto right = dr16_.switch_right();

            const bool disabled =
                left == rmcs_msgs::Switch::UNKNOWN || right == rmcs_msgs::Switch::UNKNOWN
                || (left == rmcs_msgs::Switch::DOWN && right == rmcs_msgs::Switch::DOWN);

            if (disabled == motor_disabled_)
                return;

            motor_disabled_ = disabled;
            RCLCPP_INFO(
                logger_, "[DartDualLauncher] motor %s (switch L/R = %d/%d)",
                disabled ? "DISABLED" : "ENABLED", static_cast<int>(left),
                static_cast<int>(right));
        }
    };

    // CBoardBridge：同步带 + 后两路底盘调平电机 + 两颗 LK 装填电机（CAN2）
    struct CBoardBridge final : librmcs::board::CBoard::Callback {
        static constexpr const auto& kMotorBus = Spec::kCans.kCan1;
        static constexpr const auto& kLkBus = Spec::kCans.kCan2;
        static constexpr std::uint32_t kLkLeftCanId = 0x141;
        static constexpr std::uint32_t kLkRightCanId = 0x145;

        CBoardBridge(LauncherDevices& devices, const LauncherConfig& config)
            : devices_(devices)
            , use_dr16_(config.dr16_source == BoardSource::kCBoard)
            , use_imu_(config.imu_source == BoardSource::kCBoard)
            , board_(std::make_unique<librmcs::board::CBoard>(*this, config.board_serial_c_board)) {
            send_lk_startup();
        }

        void send_lk_startup() {
            auto tx = board_->start_transmit();
            auto startup = device::LkMotor::generate_startup_command();
            tx.can_transmit(kLkBus, {.can_id = kLkLeftCanId, .can_data = startup.as_bytes()});
            tx.can_transmit(kLkBus, {.can_id = kLkRightCanId, .can_data = startup.as_bytes()});
        }

        void transmit() {
            if (++tick_ == 100 || tick_ == 200)
                send_lk_startup(); // 上电窗口内补发两次启动帧，覆盖电机上电稍慢的时序

            auto builder = board_->start_transmit();
            builder.can_transmit(
                kMotorBus,
                {
                    .can_id = 0x200,
                    .can_data =
                        device::CanPacket8{
                            devices_.motor_command(devices_.chassis_motors_[kBackLeft]),
                            devices_.motor_command(devices_.belt_left_motor_),
                            devices_.motor_command(devices_.belt_right_motor_),
                            devices_.motor_command(devices_.chassis_motors_[kBackRight]),
                        }
                            .as_bytes(),
                });

            auto left_lk_cmd = devices_.filling_lift_motors_[0].generate_command();
            auto right_lk_cmd = devices_.filling_lift_motors_[1].generate_command();
            builder.can_transmit(kLkBus, {.can_id = kLkLeftCanId, .can_data = left_lk_cmd.as_bytes()});
            builder.can_transmit(
                kLkBus, {.can_id = kLkRightCanId, .can_data = right_lk_cmd.as_bytes()});
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (use_dr16_ && uart == Spec::kUarts.kDbus)
                devices_.dr16_.store_status(data.uart_data.data(), data.uart_data.size());
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            if (use_imu_)
                devices_.imu_.store_accelerometer_status(data.x, data.y, data.z);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            if (use_imu_)
                devices_.imu_.store_gyroscope_status(data.x, data.y, data.z);
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;

            if (can == kMotorBus) {
                switch (data.can_id) {
                case 0x201: devices_.chassis_motors_[kBackLeft].store_status(data.can_data); break;
                case 0x202: devices_.belt_left_motor_.store_status(data.can_data); break;
                case 0x203: devices_.belt_right_motor_.store_status(data.can_data); break;
                case 0x204: devices_.chassis_motors_[kBackRight].store_status(data.can_data); break;
                default: break;
                }
            } else if (can == kLkBus) {
                if (data.can_id == kLkLeftCanId)
                    devices_.filling_lift_motors_[0].store_status(data.can_data);
                else if (data.can_id == kLkRightCanId)
                    devices_.filling_lift_motors_[1].store_status(data.can_data);
            }
        }

        LauncherDevices& devices_;
        bool use_dr16_;
        bool use_imu_;
        std::unique_ptr<librmcs::board::CBoard> board_;
        std::uint64_t tick_{0};
    };

    // LiteBoardBridge：CAN0 带 yaw/弹舱/前两腿，CAN1 带 CAN IO 扩展板（两舵机 + 五微动）
    struct LiteBoardBridge final : librmcs::board::RmcsBoardLite::Callback {
        static constexpr const auto& kMotorBus = Spec::kCans.kCan0;
        static constexpr const auto& kIoBoardBus = Spec::kCans.kCan1;

        LiteBoardBridge(LauncherDevices& devices, const LauncherConfig& config)
            : devices_(devices)
            , use_dr16_(config.dr16_source == BoardSource::kLiteBoard)
            , use_imu_(config.imu_source == BoardSource::kLiteBoard)
            , board_(
                  std::make_unique<librmcs::board::RmcsBoardLite>(
                      *this, config.board_serial_lite_board)) {}

        void transmit() {
            auto builder = board_->start_transmit();
            builder.can_transmit(
                kMotorBus,
                {
                    .can_id = 0x200,
                    .can_data =
                        device::CanPacket8{
                            devices_.motor_command(devices_.yaw_motor_),
                            devices_.motor_command(devices_.carriage_motor_),
                            devices_.motor_command(devices_.chassis_motors_[kFrontLeft]),
                            devices_.motor_command(devices_.chassis_motors_[kFrontRight]),
                        }
                            .as_bytes(),
                });

            devices_.io_board_.step_tx(
                device::CanIoBoard::steady_now_ns(),
                [&](std::uint32_t can_id, std::span<const std::byte> bytes) {
                    builder.can_transmit(kIoBoardBus, {.can_id = can_id, .can_data = bytes});
                });
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (use_dr16_ && uart == Spec::kUarts.kDbus)
                devices_.dr16_.store_status(data.uart_data.data(), data.uart_data.size());
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            if (use_imu_)
                devices_.imu_.store_accelerometer_status(data.x, data.y, data.z);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            if (use_imu_)
                devices_.imu_.store_gyroscope_status(data.x, data.y, data.z);
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;

            if (can == kIoBoardBus) {
                devices_.io_board_.store_status(data.can_id, data.can_data);
                return;
            }
            if (can == kMotorBus) {
                switch (data.can_id) {
                case 0x201: devices_.yaw_motor_.store_status(data.can_data); break;
                case 0x202: devices_.carriage_motor_.store_status(data.can_data); break;
                case 0x203: devices_.chassis_motors_[kFrontLeft].store_status(data.can_data); break;
                case 0x204: devices_.chassis_motors_[kFrontRight].store_status(data.can_data); break;
                default: break;
                }
            }
        }

        LauncherDevices& devices_;
        bool use_dr16_;
        bool use_imu_;
        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    LauncherConfig load_config() {
        LauncherConfig config;
        get_parameter_or("board_serial_c_board", config.board_serial_c_board, std::string{});
        get_parameter_or("board_serial_lite_board", config.board_serial_lite_board, std::string{});

        std::string dr16_src = "c_board";
        std::string imu_src = "lite_board";
        get_parameter_or("dr16_source", dr16_src, std::string{"c_board"});
        get_parameter_or("imu_source", imu_src, std::string{"lite_board"});
        config.dr16_source = parse_source("dr16_source", dr16_src);
        config.imu_source = parse_source("imu_source", imu_src);

        get_parameter_or("imu_swap_axes", config.imu_swap_axes, false);
        get_parameter_or("imu_pitch_sign", config.imu_pitch_sign, 1.0);
        get_parameter_or("imu_roll_sign", config.imu_roll_sign, 1.0);

        double free_us = 1970.0;
        double lock_us = 2060.0;
        double block_us = 2000.0;
        double release_us = 1500.0;
        get_parameter_or("trigger_servo_free_us", free_us, 1970.0);
        get_parameter_or("trigger_servo_lock_us", lock_us, 2060.0);
        get_parameter_or("filling_servo_block_us", block_us, 2000.0);
        get_parameter_or("filling_servo_release_us", release_us, 1500.0);
        config.servo_free_ms = std::clamp(free_us, 500.0, 2500.0) / 1000.0;
        config.servo_lock_ms = std::clamp(lock_us, 500.0, 2500.0) / 1000.0;
        config.filling_block_ms = std::clamp(block_us, 500.0, 2500.0) / 1000.0;
        config.filling_release_ms = std::clamp(release_us, 500.0, 2500.0) / 1000.0;
        return config;
    }

    BoardSource parse_source(const char* param_name, std::string_view value) const {
        if (value == "c_board")
            return BoardSource::kCBoard;
        if (value == "lite_board")
            return BoardSource::kLiteBoard;

        RCLCPP_ERROR(
            get_logger(),
            "[DartDualLauncher] unknown %s=\"%.*s\" (expected \"c_board\" or \"lite_board\")",
            param_name, static_cast<int>(value.size()), value.data());
        throw std::invalid_argument(std::string{"unknown "} + param_name);
    }

    static const char* source_name(BoardSource source) {
        return source == BoardSource::kCBoard ? "c_board" : "lite_board";
    }

    void command_before_updating() { devices_.bind_optional_command_inputs(); }

    void command_update() {
        devices_.before_command_transmit();
        c_board_->transmit();
        lite_board_->transmit();
    }

    std::shared_ptr<CommandComponent> command_component_;
    LauncherConfig config_;
    LauncherDevices devices_;
    std::unique_ptr<CBoardBridge> c_board_;
    std::unique_ptr<LiteBoardBridge> lite_board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::DartDualLauncher, rmcs_executor::Component)
