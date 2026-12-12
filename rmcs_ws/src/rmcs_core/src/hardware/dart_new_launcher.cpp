#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include "hardware/device/bmi088.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/limit_switch.hpp"
#include "hardware/device/pwm_servo.hpp"
#include "hardware/device/remote_control.hpp"

#include <librmcs/board/rmcs_board_pro.hpp>
#include <librmcs/data/datas.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::hardware {

// ─────────────────────────────────────────────────────────────────────────────
// DartNewLauncher
//   飞镖发射机构硬件组件（Board Pro）。
//   硬件端口映射：
//     - CAN1 (0x200): ID1=back_left, ID2=belt_left, ID3=belt_right(reversed), ID4=back_right
//     - CAN2 (0x200): ID1=yaw,       ID2=carriage,  ID3=front_left,           ID4=front_right
//     - PWM3        : trigger_servo (50Hz；0.0/1.0 对应脉宽由参数 trigger_servo_{free,lock}_us 指定)
//     - SpiI2cSocket1(5)              : carriage 微动开关（原 4z 左前借用；上拉，按下低电平有效）
//     - Uart0Tx(12)/Socket3(7)/2(6)/4(8): 4z 左前/右前/左后/右后底部微动（上拉，按下低电平有效）
//     - 板载 Bmi088 : 输出 /dart/chassis/imu/{pitch,roll,pitch_rate,roll_rate}
// ─────────────────────────────────────────────────────────────────────────────
class DartNewLauncher
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    DartNewLauncher()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
        , command_component_(
              create_partner_component<CommandComponent>(
                  get_component_name() + "_command", *this)) {

        std::string board_serial;
        get_parameter_or("board_serial", board_serial, std::string{});
        dart_board_ = std::make_unique<DartBoard>(*this, *command_component_, board_serial);
    }

    DartNewLauncher(const DartNewLauncher&) = delete;
    DartNewLauncher& operator=(const DartNewLauncher&) = delete;
    DartNewLauncher(DartNewLauncher&&) = delete;
    DartNewLauncher& operator=(DartNewLauncher&&) = delete;

    ~DartNewLauncher() override = default;

    void update() override { dart_board_->update(); }

private:
    static constexpr std::size_t kChassisAxisCount = 4;
    static constexpr std::array<const char*, kChassisAxisCount> kChassisPrefixes{
        "/dart/chassis/front_left_motor",
        "/dart/chassis/front_right_motor",
        "/dart/chassis/back_left_motor",
        "/dart/chassis/back_right_motor",
    };

    class CommandComponent : public rmcs_executor::Component {
    public:
        explicit CommandComponent(DartNewLauncher& owner)
            : owner_(owner) {}

        void before_updating() override { owner_.command_before_updating(); }
        void update() override { owner_.command_update(); }

    private:
        DartNewLauncher& owner_;
    };

    struct DartBoard final : librmcs::board::RmcsBoardPro::Callback {
        static double read_servo_high_ms(
            rclcpp::Node& node, const char* param_name, double default_us) {
            double pulse_us = default_us;
            node.get_parameter_or(param_name, pulse_us, default_us);
            return std::clamp(pulse_us, 500.0, 2500.0) / 1000.0;
        }

        explicit DartBoard(
            DartNewLauncher& launcher, rmcs_executor::Component& launcher_command,
            std::string_view board_serial = {})
            : logger_(launcher.get_logger())
            , imu_(1000.0, 0.2, 0.0)
            , micro_switch_(launcher, "/dart/micro_switch")
            , chassis_limit_switches_{
                  device::LimitSwitch{launcher, std::string{kChassisPrefixes[0]} + "/bottom_limit_switch"},
                  device::LimitSwitch{launcher, std::string{kChassisPrefixes[1]} + "/bottom_limit_switch"},
                  device::LimitSwitch{launcher, std::string{kChassisPrefixes[2]} + "/bottom_limit_switch"},
                  device::LimitSwitch{launcher, std::string{kChassisPrefixes[3]} + "/bottom_limit_switch"},
              }
            , chassis_motors_{
                  device::DjiMotor{launcher, launcher_command, kChassisPrefixes[0]},
                  device::DjiMotor{launcher, launcher_command, kChassisPrefixes[1]},
                  device::DjiMotor{launcher, launcher_command, kChassisPrefixes[2]},
                  device::DjiMotor{launcher, launcher_command, kChassisPrefixes[3]},
              }
            , carriage_motor_(launcher, launcher_command, "/dart/carriage_motor")
            , belt_left_motor_(launcher, launcher_command, "/dart/belt/left_motor")
            , belt_right_motor_(launcher, launcher_command, "/dart/belt/right_motor")
            , yaw_motor_(launcher, launcher_command, "/dart/yaw_motor")
            , remote_control_(launcher)
            , servo_free_ms_(read_servo_high_ms(launcher, "trigger_servo_free_us", 1970.0))
            , servo_lock_ms_(read_servo_high_ms(launcher, "trigger_servo_lock_us", 2060.0))
            , trigger_servo_{
                  launcher_command, "/dart/trigger_servo", 20.0, servo_free_ms_, servo_lock_ms_,
                  /*required=*/false} {

            launcher.get_parameter_or("imu_swap_axes", imu_swap_axes_, false);
            launcher.get_parameter_or("imu_pitch_sign", imu_pitch_sign_, 1.0);
            launcher.get_parameter_or("imu_roll_sign", imu_roll_sign_, 1.0);

            // 调试观察输出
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

            // CAN1: ID1=back_left, ID2=belt_left, ID3=belt_right(reversed), ID4=back_right
            belt_left_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());

            belt_right_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .set_reversed()
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());

            chassis_motors_[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());

            chassis_motors_[3].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());

            // CAN2: ID1=yaw, ID2=carriage, ID3=front_left, ID4=front_right
            yaw_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());

            carriage_motor_.configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .set_reduction_ratio(19.)
                    .enable_multi_turn_angle());

            chassis_motors_[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());

            chassis_motors_[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                    .set_reduction_ratio(1.)
                    .enable_multi_turn_angle());

            board_ = std::make_unique<librmcs::board::RmcsBoardPro>(*this, board_serial);

            // 微动开关全部上拉、按下低电平有效（已通过 pwm_test 实测确认）：
            //   carriage: SpiI2cSocket1(ch5，借用原 4z 左前接口)
            //   4z fl/fr/bl/br: Uart0Tx(ch12)/SpiI2cSocket3(ch7)/2(ch6)/4(ch8)
            // 扳机舵机：PWM3 (50Hz)，上电默认锁住（1.0）
            {
                auto init_tx = board_->start_transmit();
                constexpr std::uint16_t kReadPeriodMs = 10;
                const auto read_cfg = librmcs::data::GpioReadConfigView{
                    .period_ms = kReadPeriodMs,
                    .pull = librmcs::data::GpioPull::kUp,
                };
                init_tx.gpio_digital_read(Spec::kGpios.kSpiI2cSocket1, read_cfg);
                for (const auto* gpio : kChassisLimitGpios) {
                    init_tx.gpio_digital_read(*gpio, read_cfg);
                }
                init_tx.gpio_analog_write(
                    Spec::kGpios.kPwm3,
                    librmcs::data::GpioAnalogDataView{
                        .value = trigger_servo_.generate_duty_cycle(1.0)});
            }

            remote_control_.register_dr16(&dr16_);

            RCLCPP_INFO(
                logger_,
                "[DartNewLauncher] ready (CAN1: ID1=BL, ID2=belt_L, ID3=belt_R, ID4=BR; "
                "CAN2: ID1=yaw, ID2=carriage, ID3=FL, ID4=FR; "
                "switches: carriage=SpiI2cSocket1(5), 4z=ch12/ch7/ch6/ch8; "
                "PWM3 servo: free=%.0fus lock=%.0fus)",
                servo_free_ms_ * 1000.0, servo_lock_ms_ * 1000.0);
        }

        void bind_optional_command_inputs() {
            if (!trigger_servo_.ready()) {
                trigger_servo_.bind_fallback(1.0);
                RCLCPP_WARN(
                    logger_,
                    "[DartNewLauncher] \"/dart/trigger_servo/value\" unbound, locked at 1.0");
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

        void command_update() { can_transmit(); }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus)
                dr16_.store_status(data.uart_data.data(), data.uart_data.size());
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            imu_.store_accelerometer_status(data.x, data.y, data.z);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            imu_.store_gyroscope_status(data.x, data.y, data.z);
        }

        void gpio_digital_read_result_callback(
            const Spec::Gpio& gpio, const View::GpioDigital& data) override {
            if (gpio == Spec::kGpios.kSpiI2cSocket1) {
                micro_switch_.store_status(!data.high);
                return;
            }
            for (std::size_t i = 0; i < kChassisAxisCount; ++i) {
                if (gpio == *kChassisLimitGpios[i]) {
                    chassis_limit_switches_[i].store_status(!data.high);
                    return;
                }
            }
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;

            const auto can_id = data.can_id;

            if (can == Spec::kCans.kCan1) {
                if (can_id == 0x201) {
                    chassis_motors_[2].store_status(data.can_data);
                } else if (can_id == 0x202) {
                    belt_left_motor_.store_status(data.can_data);
                } else if (can_id == 0x203) {
                    belt_right_motor_.store_status(data.can_data);
                } else if (can_id == 0x204) {
                    chassis_motors_[3].store_status(data.can_data);
                }
            } else if (can == Spec::kCans.kCan2) {
                if (can_id == 0x201) {
                    yaw_motor_.store_status(data.can_data);
                } else if (can_id == 0x202) {
                    carriage_motor_.store_status(data.can_data);
                } else if (can_id == 0x203) {
                    chassis_motors_[0].store_status(data.can_data);
                } else if (can_id == 0x204) {
                    chassis_motors_[1].store_status(data.can_data);
                }
            }
        }

        void can_transmit() {
            auto builder = board_->start_transmit();
            const double nan = std::numeric_limits<double>::quiet_NaN();

            *applied_torque_ = carriage_motor_.control_torque();

            // 扳机舵机：Board Pro 硬件 PWM3（0.0=释放, 1.0=锁住；断控/急停强制锁住）
            builder.gpio_analog_write(
                Spec::kGpios.kPwm3,
                librmcs::data::GpioAnalogDataView{
                    .value = motor_disabled_ ? trigger_servo_.generate_duty_cycle(1.0)
                                             : trigger_servo_.generate_duty_cycle()});

            builder.can_transmit(
                Spec::kCans.kCan1, //
                {
                    .can_id = 0x200,
                    .can_data =
                        device::CanPacket8{
                            motor_disabled_ ? chassis_motors_[2].generate_command(nan)
                                            : chassis_motors_[2].generate_command(),
                            motor_disabled_ ? belt_left_motor_.generate_command(nan)
                                            : belt_left_motor_.generate_command(),
                            motor_disabled_ ? belt_right_motor_.generate_command(nan)
                                            : belt_right_motor_.generate_command(),
                            motor_disabled_ ? chassis_motors_[3].generate_command(nan)
                                            : chassis_motors_[3].generate_command(),
                        }
                            .as_bytes(),
                });

            builder.can_transmit(
                Spec::kCans.kCan2, //
                {
                    .can_id = 0x200,
                    .can_data =
                        device::CanPacket8{
                            motor_disabled_ ? yaw_motor_.generate_command(nan)
                                            : yaw_motor_.generate_command(),
                            motor_disabled_ ? carriage_motor_.generate_command(nan)
                                            : carriage_motor_.generate_command(),
                            motor_disabled_ ? chassis_motors_[0].generate_command(nan)
                                            : chassis_motors_[0].generate_command(),
                            motor_disabled_ ? chassis_motors_[1].generate_command(nan)
                                            : chassis_motors_[1].generate_command(),
                        }
                            .as_bytes(),
                });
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

            const double raw_pitch = imu_swap_axes_ ? std_roll : std_pitch;
            const double raw_roll = imu_swap_axes_ ? std_pitch : std_roll;
            const double raw_pitch_rate = imu_swap_axes_ ? std_roll_rate : std_pitch_rate;
            const double raw_roll_rate = imu_swap_axes_ ? std_pitch_rate : std_roll_rate;

            *chassis_imu_pitch_ = imu_pitch_sign_ * raw_pitch;
            *chassis_imu_roll_ = imu_roll_sign_ * raw_roll;
            *chassis_imu_pitch_rate_ = imu_pitch_sign_ * raw_pitch_rate;
            *chassis_imu_roll_rate_ = imu_roll_sign_ * raw_roll_rate;
        }

        // 失能条件：遥控器未接/掉线，或左右拨杆双下急停
        void update_motor_enable() {
            const auto left = dr16_.switch_left();
            const auto right = dr16_.switch_right();

            const bool disabled = left == rmcs_msgs::Switch::UNKNOWN
                               || right == rmcs_msgs::Switch::UNKNOWN
                               || (left == rmcs_msgs::Switch::DOWN
                                   && right == rmcs_msgs::Switch::DOWN);

            if (disabled == motor_disabled_)
                return;

            motor_disabled_ = disabled;
            RCLCPP_INFO(
                logger_, "[DartNewLauncher] motor %s (switch L/R = %d/%d)",
                disabled ? "DISABLED" : "ENABLED", static_cast<int>(left),
                static_cast<int>(right));
        }

        static constexpr std::array<const Spec::Gpio*, kChassisAxisCount> kChassisLimitGpios{
            &Spec::kGpios.kUart0Tx,      // ch12: front_left (原 ch5 已借给 carriage)
            &Spec::kGpios.kSpiI2cSocket3, // ch7: front_right
            &Spec::kGpios.kSpiI2cSocket2, // ch6: back_left
            &Spec::kGpios.kSpiI2cSocket4, // ch8: back_right
        };

        rclcpp::Logger logger_;

        device::Bmi088 imu_;
        bool imu_swap_axes_{false};
        double imu_pitch_sign_{1.0};
        double imu_roll_sign_{1.0};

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
        double servo_free_ms_{1.97};
        double servo_lock_ms_{2.06};
        device::PWMServo trigger_servo_;

        OutputInterface<double> remote_switch_left_;
        OutputInterface<double> remote_switch_right_;
        OutputInterface<double> remote_valid_;
        OutputInterface<double> applied_torque_;

        bool motor_disabled_{true};

        std::unique_ptr<librmcs::board::RmcsBoardPro> board_;
    };

    void command_before_updating() { dart_board_->bind_optional_command_inputs(); }
    void command_update() { dart_board_->command_update(); }

    std::shared_ptr<CommandComponent> command_component_;
    std::unique_ptr<DartBoard> dart_board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::DartNewLauncher, rmcs_executor::Component)
