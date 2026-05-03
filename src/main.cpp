#include "motor_ros2/motor_cfg.h"

#include <atomic>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>
#include <tuple>

class MotorControlSample : public rclcpp::Node {
public:
  MotorControlSample()
  : rclcpp::Node("motor_control_set_node")
  {
    this->declare_parameter<std::string>("can_interface", "can0");
    this->declare_parameter<int>("master_id", 0xFF);
    this->declare_parameter<int>("motor_id", 0x01);

    // 0: ROBSTRIDE_00
    // 1: ROBSTRIDE_01
    // 2: ROBSTRIDE_02
    // 3: ROBSTRIDE_03
    // 4: ROBSTRIDE_04
    // 5: ROBSTRIDE_05
    // 6: ROBSTRIDE_06
    this->declare_parameter<int>("actuator_type", 3);

    // 0: MIT/Motion
    // 1: Position PP
    // 2: Velocity
    // 3: Current
    // 4: Set Zero
    // 5: Position CSP
    this->declare_parameter<int>("control_mode", 0);

    this->declare_parameter<float>("target_position", 0.0f);
    this->declare_parameter<float>("target_velocity", 0.0f);
    this->declare_parameter<float>("target_torque", 0.0f);
    this->declare_parameter<float>("p_gain", 1.0f);
    this->declare_parameter<float>("d_gain", 0.1f);

    this->declare_parameter<float>("velocity_command", 0.0f);
    this->declare_parameter<float>("current_command", 0.0f);
    this->declare_parameter<float>("pp_speed", 1.0f);
    this->declare_parameter<float>("pp_acceleration", 0.5f);
    this->declare_parameter<float>("csp_speed", 1.0f);

    this->declare_parameter<int>("loop_ms", 1);

    can_interface_ = this->get_parameter("can_interface").as_string();
    master_id_ = this->get_parameter("master_id").as_int();
    motor_id_ = this->get_parameter("motor_id").as_int();
    actuator_type_ = this->get_parameter("actuator_type").as_int();
    control_mode_ = this->get_parameter("control_mode").as_int();

    motor_ = std::make_unique<RobStrideMotor>(
      can_interface_,
      static_cast<uint8_t>(master_id_),
      static_cast<uint8_t>(motor_id_),
      actuator_type_
    );

    motor_->Get_RobStrite_Motor_parameter(0x7005);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    motor_->enable_motor();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    running_ = true;
    worker_thread_ = std::thread(&MotorControlSample::execute_loop, this);
  }

  ~MotorControlSample()
  {
    running_ = false;

    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }

    if (motor_) {
      motor_->send_motion_command(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      motor_->Disenable_Motor(0);
    }
  }

  void execute_loop()
  {
    while (running_) {
      control_mode_ = this->get_parameter("control_mode").as_int();

      int loop_ms = this->get_parameter("loop_ms").as_int();
      if (loop_ms < 1) {
        loop_ms = 1;
      }

      float position_feedback = 0.0f;
      float velocity_feedback = 0.0f;
      float torque_feedback = 0.0f;
      float temperature = 0.0f;

      if (control_mode_ == 0) {
        float target_position =
          static_cast<float>(this->get_parameter("target_position").as_double());
        float target_velocity =
          static_cast<float>(this->get_parameter("target_velocity").as_double());
        float target_torque =
          static_cast<float>(this->get_parameter("target_torque").as_double());
        float p_gain =
          static_cast<float>(this->get_parameter("p_gain").as_double());
        float d_gain =
          static_cast<float>(this->get_parameter("d_gain").as_double());

        auto feedback = motor_->send_motion_command(
          target_torque,
          target_position,
          target_velocity,
          p_gain,
          d_gain
        );

        std::tie(position_feedback, velocity_feedback, torque_feedback, temperature) = feedback;

        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          100,
          "pos: %.3f rad | p: %.2f | d: %.2f | temp: %.1f C",
          position_feedback,
          p_gain,
          d_gain,
          temperature
        );
      }
      else if (control_mode_ == 1) {
        float pp_speed =
          static_cast<float>(this->get_parameter("pp_speed").as_double());
        float pp_acceleration =
          static_cast<float>(this->get_parameter("pp_acceleration").as_double());
        float target_position =
          static_cast<float>(this->get_parameter("target_position").as_double());

        auto feedback = motor_->RobStrite_Motor_PosPP_control(
          pp_speed,
          pp_acceleration,
          target_position
        );

        std::tie(position_feedback, velocity_feedback, torque_feedback, temperature) = feedback;

        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          100,
          "pos: %.3f rad | pp_speed: %.2f | temp: %.1f C",
          position_feedback,
          pp_speed,
          temperature
        );
      }
      else if (control_mode_ == 2) {
        float velocity_command =
          static_cast<float>(this->get_parameter("velocity_command").as_double());

        auto feedback = motor_->send_velocity_mode_command(velocity_command);

        std::tie(position_feedback, velocity_feedback, torque_feedback, temperature) = feedback;

        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          100,
          "pos: %.3f rad | vel_cmd: %.2f | temp: %.1f C",
          position_feedback,
          velocity_command,
          temperature
        );
      }
      else if (control_mode_ == 3) {
        float current_command =
          static_cast<float>(this->get_parameter("current_command").as_double());

        auto feedback = motor_->RobStrite_Motor_Current_control(current_command);

        std::tie(position_feedback, velocity_feedback, torque_feedback, temperature) = feedback;

        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          100,
          "pos: %.3f rad | current_cmd: %.2f | temp: %.1f C",
          position_feedback,
          current_command,
          temperature
        );
      }
      else if (control_mode_ == 4) {
        motor_->RobStrite_Motor_Set_Zero_control();

        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "set zero command sent"
        );
      }
      else if (control_mode_ == 5) {
        float csp_speed =
          static_cast<float>(this->get_parameter("csp_speed").as_double());
        float target_position =
          static_cast<float>(this->get_parameter("target_position").as_double());

        auto feedback = motor_->RobStrite_Motor_PosCSP_control(
          csp_speed,
          target_position
        );

        std::tie(position_feedback, velocity_feedback, torque_feedback, temperature) = feedback;

        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          100,
          "pos: %.3f rad | csp_speed: %.2f | temp: %.1f C",
          position_feedback,
          csp_speed,
          temperature
        );
      }
      else {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "Invalid control_mode: %d. Use 0~5.",
          control_mode_
        );
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(loop_ms));
    }
  }

private:
  std::thread worker_thread_;
  std::atomic<bool> running_{false};

  std::unique_ptr<RobStrideMotor> motor_;

  std::string can_interface_;
  int master_id_;
  int motor_id_;
  int actuator_type_;
  int control_mode_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto controller = std::make_shared<MotorControlSample>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}