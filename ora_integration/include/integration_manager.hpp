#ifndef INTEGRATION_MANAGER_HPP_
#define INTEGRATION_MANAGER_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"

// Messages
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"

// Services
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"

using State = lifecycle_msgs::msg::State;
using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
using Transition = lifecycle_msgs::msg::Transition;

struct ManagedNode
{
  std::string node_name;
  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state_client;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr get_state_client;
  uint8_t current_state = State::PRIMARY_STATE_UNKNOWN;
  uint8_t diagnostic_level = DiagnosticStatus::STALE;
  bool update_pending = false;
  std::chrono::steady_clock::time_point last_diagnostic;
  std::chrono::steady_clock::time_point last_transition;
};

class IntegrationManager : public rclcpp::Node
{
public:
  IntegrationManager(const rclcpp::NodeOptions& options);

private:
  rclcpp::TimerBase::SharedPtr management_timer_;

  std::vector<std::string> managed_node_names_;
  std::unordered_map<std::string, ManagedNode> managed_nodes_;

  void initialize_managed_nodes();
  void request_state(const std::string & node_name);
  void request_transition(const std::string & node_name, const uint8_t transition);
  void management_callback();
  void evaluate_node(const std::string & node_name);

  const char* to_string(const uint8_t state);

  // Subscriber Callbacks
  void diagnosticCallback(
    const std::shared_ptr<diagnostic_msgs::msg::DiagnosticArray> msg
  );

  // Subscriber
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_subscriber_;
};

#endif // INTEGRATION_MANAGER_HPP_