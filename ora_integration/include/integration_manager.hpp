#ifndef INTEGRATION_MANAGER_HPP_
#define INTEGRATION_MANAGER_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

// Messages
#include "lifecycle_msgs/msg/state.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"

// Services
#include "lifecycle_msgs/srv/change_state.hpp"

class IntegrationManager : public rclcpp::Node
{
public:
  IntegrationManager();

private:
  std::vector<std::string> managed_node_names_;

  // Subscriber Callbacks
  void diagnosticCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped msg
  );
};

#endif // INTEGRATION_MANAGER_HPP_