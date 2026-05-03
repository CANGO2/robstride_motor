#include "motor_ros2/motor_cfg.h"

#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>

class MotorMonitorNode : public rclcpp::Node {
public:
  MotorMonitorNode()
  : Node("motor_monitor_node")
  {
    declare_parameter<std::string>("can_interface", "can0");
    declare_parameter<int>("master_id", 0xFF);
    declare_parameter<int>("motor_id", 0x01);
    declare_parameter<int>("actuator_type", 3);

    declare_parameter<double>("zero_tolerance_deg", 5.0);
    declare_parameter<int>("loop_ms", 200);

    can_interface_ = get_parameter("can_interface").as_string();
    master_id_ = get_parameter("master_id").as_int();
    motor_id_ = get_parameter("motor_id").as_int();
    actuator_type_ = get_parameter("actuator_type").as_int();

    motor_ = std::make_unique<RobStrideMotor>(
      can_interface_,
      static_cast<uint8_t>(master_id_),
      static_cast<uint8_t>(motor_id_),
      actuator_type_
    );

    timer_ = create_wall_timer(
      std::chrono::milliseconds(get_parameter("loop_ms").as_int()),
      std::bind(&MotorMonitorNode::monitor_loop, this)
    );
  }

private:
  void monitor_loop()
  {
    double zero_tolerance_deg = get_parameter("zero_tolerance_deg").as_double();

    try {
      // 0x7019 = mechPos, 현재 기계각 rad
      motor_->Get_RobStrite_Motor_parameter(0x7019);

      double pos_rad = motor_->drw.mechPos.data;
      double pos_deg = pos_rad * 180.0 / M_PI;

      if (std::abs(pos_deg) <= zero_tolerance_deg) {
        RCLCPP_INFO(
          get_logger(),
          "pos: %.3f rad | %.2f deg | ZERO OK",
          pos_rad,
          pos_deg
        );
      } else {
        RCLCPP_WARN(
          get_logger(),
          "pos: %.3f rad | %.2f deg | ZERO NOT OK",
          pos_rad,
          pos_deg
        );
      }
    }
    catch (const std::exception &e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "monitor failed: %s",
        e.what()
      );
    }
  }

  std::unique_ptr<RobStrideMotor> motor_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string can_interface_;
  int master_id_;
  int motor_id_;
  int actuator_type_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
