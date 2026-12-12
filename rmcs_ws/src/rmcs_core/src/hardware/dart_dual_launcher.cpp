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
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/limit_switch.hpp"
#include "hardware/device/pwm_servo.hpp"
#include "hardware/device/remote_control.hpp"

#include <librmcs/board/c_board.hpp>
#include <librmcs/board/rmcs_board_lite.hpp>
#include <librmcs/data/datas.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::hardware {

// ─────────────────────────────────────────────────────────────────────────────
// DartDualLauncher
//   飞镖发射机构双板硬件组件（C 板 + RMCS Board Lite）。
//   对外发布与订阅完全对齐 DartNewLauncher 的 /dart/... 接口黑板，上层控制器与
//   DartAgent 无需修改即可直接复用。
//
//   物理端口映射：
//     1) C 板（CBoard）：
//        - CAN1 (0x200): ID1=back_left, ID2=belt_left, ID3=belt_right(reversed), ID4=back_right
//        - CAN2        : 预留给后续接入的 LK 电机
//        - PWM3        : trigger_servo (50Hz；0.0/1.0 对应脉宽由参数 trigger_servo_{free,lock}_us 指定)
//        - PWM1 / PWM2 : 4z 后左 / 后右底部微动开关（上拉、按下低电平有效）
//     2) Lite 板（RmcsBoardLite）：
//        - CAN0 (0x200): ID1=yaw, ID2=carriage(reversed), ID3=front_left, ID4=front_right
//        - UART0 RX/TX : 4z 前左 / 前右底部微动开关（上拉、按下低电平有效）
//        - UART1 RX    : carriage 弹舱微动开关（上拉、按下低电平有效；UART1 TX 备用）
//     3) DR16 与底盘 IMU 数据源可通过参数 dr16_source / imu_source 在两板间切换。
// ─────────────────────────────────────────────────────────────────────────────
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
            "[DartDualLauncher] ready (c_board=\"%s\", lite_board=\"%s\", dr16=%s, imu=%s)",
            config_.board_serial_c_board.c_str(), config_.board_serial_lite_board.c_str(),
            source_name(config_.dr16_source), source_name(config_.imu_source));
    }

    DartDualLauncher(const DartDualLauncher&) = delete;
    DartDualLauncher& operator=(const DartDualLauncher&) = delete;
    DartDualLauncher(DartDualLauncher&&) = delete;
    DartDualLauncher& operator=(DartDualLauncher&&) = delete;

    ~DartDualLauncher() override {
        // 先销毁两块板实例以停止底层接收线程，确保不再访问 devices_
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
        LauncherDevices(
            DartDualLauncher& launcher, rmcs_executor::Component& command,
            const LauncherConfig& config)
            : logger_(launcher.get_logger())
            , config_(config)
            , imu_(1000.0, 0.2, 0.0)
            , micro_switch_(launcher, "/dart/micro_switch")
            , chassis_limit_switches_{
                  device::LimitSwitch{
                      launcher, std::string{kChassisPrefixes[kFrontLeft]} + "/bottom_limit_switch"},
                  device::LimitSwitch{
                      launcher, std::string{kChassisPrefixes[kFrontRight]} + "/bottom_limit_switch"},
                  device::LimitSwitch{
                      launcher, std::string{kChassisPrefixes[kBackLeft]} + "/bottom_limit_switch"},
                  device::LimitSwitch{
                      launcher, std::string{kChassisPrefixes[kBackRight]} + "/bottom_limit_switch"},
              }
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
            , remote_control_(launcher)
            , trigger_servo_{
                  command, "/dart/trigger_servo", 20.0, config.servo_free_ms, config.servo_lock_ms,
                  /*required=*/false} {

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

            configure_motors();
            remote_control_.register_dr16(&dr16_);
        }

        void bind_optional_command_inputs() {
            if (!trigger_servo_.ready()) {
                trigger_servo_.bind_fallback(1.0);
                RCLCPP_WARN(
                    logger_,
                    "[DartDualLauncher] \"/dart/trigger_servo/value\" unbound, locked at 1.0");
            }
        }

        void update() {
            imu_.update_status();
            publish_imu_attitude();

            micro_switch_.update_status();
            *micro_switch_observed_ = micro_switch_.status() ? 1.0 : 0.0;

            for (std::size_t i = 0; i < kChassisAxisCount; ++i) {
                chassis_limit_switches_[i].update_status();
                *chassis_limit_observed_[i] = chassis_limit_switches_[i].status() ? 1.0 : 0.0;
                chassis_motors_[i].update_status();
            }

            dr16_.update_status();
            remote_control_.update();
            update_motor_enable();

            carriage_motor_.update_status();
            belt_left_motor_.update_status();
            belt_right_motor_.update_status();
            yaw_motor_.update_status();

            *remote_switch_left_ = static_cast<double>(dr16_.switch_left());
            *remote_switch_right_ = static_cast<double>(dr16_.switch_right());
            *remote_valid_ = dr16_.valid() ? 1.0 : 0.0;
        }

        void before_command_transmit() { *applied_torque_ = carriage_motor_.control_torque(); }

        [[nodiscard]] device::CanPacket8::Quarter
            motor_command(const device::DjiMotor& motor) const {
            constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
            return motor_disabled_ ? motor.generate_command(kNan) : motor.generate_command();
        }

        [[nodiscard]] std::uint16_t trigger_servo_duty_cycle() const {
            return motor_disabled_ ? trigger_servo_.generate_duty_cycle(1.0)
                                   : trigger_servo_.generate_duty_cycle();
        }

        rclcpp::Logger logger_;
        const LauncherConfig& config_;

        device::Bmi088 imu_;
        device::LimitSwitch micro_switch_;
        OutputInterface<double> micro_switch_observed_;

        std::array<device::LimitSwitch, kChassisAxisCount> chassis_limit_switches_;
        std::array<OutputInterface<double>, kChassisAxisCount> chassis_limit_observed_;
        std::array<device::DjiMotor, kChassisAxisCount> chassis_motors_;

        OutputInterface<double> chassis_imu_pitch_;
        OutputInterface<double> chassis_imu_roll_;
        OutputInterface<double> chassis_imu_pitch_rate_;
        OutputInterface<double> chassis_imu_roll_rate_;

        device::DjiMotor carriage_motor_;
        device::DjiMotor belt_left_motor_;
        device::DjiMotor belt_right_motor_;
        device::DjiMotor yaw_motor_;
        device::Dr16 dr16_;
        device::RemoteControl remote_control_;
        device::PWMServo trigger_servo_;

        OutputInterface<double> remote_switch_left_;
        OutputInterface<double> remote_switch_right_;
        OutputInterface<double> remote_valid_;
        OutputInterface<double> applied_torque_;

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

        // 失能条件：遥控器未接/掉线，或左右拨杆双下急停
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
                disabled ? "DISABLED" : "ENABLED", static_cast<int>(left), static_cast<int>(right));
        }
    };

    // ─────────────────────────────────────────────────────────────────────────
    // CBoardBridge：同步带 + 后两路底盘调平 + 扳机舵机 + 后两路微动 (+ 预留 CAN2 LK)
    // ─────────────────────────────────────────────────────────────────────────
    struct CBoardBridge final : librmcs::board::CBoard::Callback {
        CBoardBridge(LauncherDevices& devices, const LauncherConfig& config)
            : devices_(devices)
            , use_dr16_(config.dr16_source == BoardSource::kCBoard)
            , use_imu_(config.imu_source == BoardSource::kCBoard)
            , board_(std::make_unique<librmcs::board::CBoard>(*this, config.board_serial_c_board)) {
            auto init_tx = board_->start_transmit();
            constexpr librmcs::data::GpioReadConfigView kLimitReadCfg{
                .period_ms = 10,
                .pull = librmcs::data::GpioPull::kUp,
            };
            init_tx.gpio_digital_read(Spec::kGpios.kPwm1, kLimitReadCfg);
            init_tx.gpio_digital_read(Spec::kGpios.kPwm2, kLimitReadCfg);
            init_tx.gpio_analog_write(
                Spec::kGpios.kPwm3,
                librmcs::data::GpioAnalogDataView{
                    .value = devices_.trigger_servo_.generate_duty_cycle(1.0)});
        }

        void transmit() {
            auto builder = board_->start_transmit();

            builder.gpio_analog_write(
                Spec::kGpios.kPwm3,
                librmcs::data::GpioAnalogDataView{.value = devices_.trigger_servo_duty_cycle()});

            builder.can_transmit(
                Spec::kCans.kCan1,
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

            // CAN2 预留：后续接入 LK 电机时在此通过 Spec::kCans.kCan2 下发（如 0x141 / 0x145）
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

        void gpio_digital_read_result_callback(
            const Spec::Gpio& gpio, const View::GpioDigital& data) override {
            if (gpio == Spec::kGpios.kPwm1) {
                devices_.chassis_limit_switches_[kBackLeft].store_status(!data.high);
            } else if (gpio == Spec::kGpios.kPwm2) {
                devices_.chassis_limit_switches_[kBackRight].store_status(!data.high);
            }
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;

            if (can == Spec::kCans.kCan1) {
                switch (data.can_id) {
                case 0x201: devices_.chassis_motors_[kBackLeft].store_status(data.can_data); break;
                case 0x202: devices_.belt_left_motor_.store_status(data.can_data); break;
                case 0x203: devices_.belt_right_motor_.store_status(data.can_data); break;
                case 0x204: devices_.chassis_motors_[kBackRight].store_status(data.can_data); break;
                default: break;
                }
            }
            // CAN2 预留：后续在此解析 LK 电机反馈帧
        }

        LauncherDevices& devices_;
        bool use_dr16_;
        bool use_imu_;
        std::unique_ptr<librmcs::board::CBoard> board_;
    };

    // ─────────────────────────────────────────────────────────────────────────
    // LiteBoardBridge：Yaw + 弹舱 + 前两路底盘调平 + UART 口微动开关
    // ─────────────────────────────────────────────────────────────────────────
    struct LiteBoardBridge final : librmcs::board::RmcsBoardLite::Callback {
        LiteBoardBridge(LauncherDevices& devices, const LauncherConfig& config)
            : devices_(devices)
            , use_dr16_(config.dr16_source == BoardSource::kLiteBoard)
            , use_imu_(config.imu_source == BoardSource::kLiteBoard)
            , board_(
                  std::make_unique<librmcs::board::RmcsBoardLite>(
                      *this, config.board_serial_lite_board)) {
            auto init_tx = board_->start_transmit();
            constexpr librmcs::data::GpioReadConfigView kLimitReadCfg{
                .period_ms = 10,
                .pull = librmcs::data::GpioPull::kUp,
            };
            init_tx.gpio_digital_read(Spec::kGpios.kUart0Rx, kLimitReadCfg);
            init_tx.gpio_digital_read(Spec::kGpios.kUart0Tx, kLimitReadCfg);
            init_tx.gpio_digital_read(Spec::kGpios.kUart1Rx, kLimitReadCfg);
        }

        void transmit() {
            auto builder = board_->start_transmit();
            builder.can_transmit(
                Spec::kCans.kCan0,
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

        void gpio_digital_read_result_callback(
            const Spec::Gpio& gpio, const View::GpioDigital& data) override {
            if (gpio == Spec::kGpios.kUart0Rx) {
                devices_.chassis_limit_switches_[kFrontLeft].store_status(!data.high);
            } else if (gpio == Spec::kGpios.kUart0Tx) {
                devices_.chassis_limit_switches_[kFrontRight].store_status(!data.high);
            } else if (gpio == Spec::kGpios.kUart1Rx) {
                devices_.micro_switch_.store_status(!data.high);
            }
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;

            if (can == Spec::kCans.kCan0) {
                switch (data.can_id) {
                case 0x201: devices_.yaw_motor_.store_status(data.can_data); break;
                case 0x202: devices_.carriage_motor_.store_status(data.can_data); break;
                case 0x203: devices_.chassis_motors_[kFrontLeft].store_status(data.can_data); break;
                case 0x204:
                    devices_.chassis_motors_[kFrontRight].store_status(data.can_data);
                    break;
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
        get_parameter_or("trigger_servo_free_us", free_us, 1970.0);
        get_parameter_or("trigger_servo_lock_us", lock_us, 2060.0);
        config.servo_free_ms = std::clamp(free_us, 500.0, 2500.0) / 1000.0;
        config.servo_lock_ms = std::clamp(lock_us, 500.0, 2500.0) / 1000.0;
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
