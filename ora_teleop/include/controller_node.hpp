#ifndef CONTROLLER_NODE_HPP
#define CONTROLLER_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "ora_interfaces/srv/set_navigation.hpp"

using SetNavReq = ora_interfaces::srv::SetNavigation::Request;

class ControllerNode : public rclcpp::Node
{
public:
  ControllerNode();

private:
  // Topic Callbacks
  void joyCallback(
    const sensor_msgs::msg::Joy::SharedPtr msg
  );

  // Service Calls
  void setAuton();
  void resetNav();
  void setEstop();
  void setCourse();
  void reloadWaypoint();
  void setNavigationMode(int8_t iter);

  // Subscriber
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscriber_;

  // Service Client
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_auton_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_nav_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_estop_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_course_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reload_waypoint_client_;
  rclcpp::Client<ora_interfaces::srv::SetNavigation>::SharedPtr set_navigation_mode_client_;

  // Track auton/estop state
  bool auton_enabled_ = false;
  bool estop_enabled_ = false;
  bool practice_course_enabled_ = false;

  // Track navigation mode
  uint8_t nav_mode_ = SetNavReq::GPS;

  // Track button state
  bool set_auton_pressed_ = false;
  bool reset_nav_pressed_ = false;
  bool set_estop_pressed_ = false;
  bool set_course_pressed_ = false;
  bool reload_waypoint_pressed_ = false;
  int8_t set_nav_mode_pressed_ = 0;

  // Constants
  static constexpr uint8_t k_reset_nav_button_ = 0;
  static constexpr uint8_t k_set_estop_button_ = 1;
  static constexpr uint8_t k_set_course_button_ = 4;
  static constexpr uint8_t k_set_auton_button_ = 3;
  static constexpr uint8_t k_reload_waypoint_button_ = 15;

  static constexpr uint8_t k_set_nav_mode_axis_ = 7;
};

#endif