#include "../include/integration_manager.hpp"

IntegrationManager::IntegrationManager(const rclcpp::NodeOptions& options) :
  Node("integration_manager", options)
{
  this->declare_parameter<std::vector<std::string>>(
    "managed_node_names",
    std::vector<std::string>{}
  );
  managed_node_names_ = this->get_parameter("managed_node_names").as_string_array();

  initialize_managed_nodes();

  diagnostic_subscriber_ = this->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "diagnostics",
    10,
    [this](
      const std::shared_ptr<diagnostic_msgs::msg::DiagnosticArray> msg
    )
    {
      diagnosticCallback(msg);
    }
  );

  management_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    [this]()
    {
      management_callback();
    }
  );
}

void IntegrationManager::initialize_managed_nodes()
{
  RCLCPP_INFO(
    this->get_logger(),
    "Initializing managed nodes..."
  );

  for (const auto & node_name : managed_node_names_)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Adding %s...",
      node_name.c_str()
    );

    ManagedNode m_node;
    m_node.node_name = node_name;
    m_node.change_state_client = this->create_client<lifecycle_msgs::srv::ChangeState>(
      node_name + "/change_state"
    );
    m_node.get_state_client = this->create_client<lifecycle_msgs::srv::GetState>(
      node_name + "/get_state"
    );

    if (managed_nodes_.try_emplace(node_name, m_node).second)
    {
      RCLCPP_INFO(
        this->get_logger(),
        "%s added successfully.",
        node_name.c_str()
      );
    }
    else
    {
      RCLCPP_WARN(
        this->get_logger(),
        "Enountered an issue when attempting to emplace %s into managed_nodes_",
        node_name.c_str()
      );
    }
  }

  RCLCPP_INFO(
    this->get_logger(),
    "All nodes initialized."
  );
}

void IntegrationManager::request_state(const std::string & node_name)
{
  auto & node = managed_nodes_[node_name];

  if (node.update_pending)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Request pending, waiting to get the state"
    );
    return;
  }

  auto client = node.get_state_client;

  if (!client->service_is_ready())
  {
    RCLCPP_INFO(
      this->get_logger(),
      "%s get_state service is not ready yet.",
      node_name.c_str()
    );

    return;
  }
  
  auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();

  node.update_pending = true;

  client->async_send_request(
    request,
    [this, node_name](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future)
    {
      managed_nodes_[node_name].update_pending = false;
      managed_nodes_[node_name].current_state = future.get()->current_state.id;
      evaluate_node(node_name);
    }
  );
}

void IntegrationManager::request_transition(
  const std::string & node_name,
  const uint8_t transition
)
{
  auto & node = managed_nodes_[node_name];

  if (node.update_pending)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Request pending, waiting to perform transition"
    );
    return;
  }

  auto client = node.change_state_client;

  if (!client->service_is_ready())
  {
    RCLCPP_INFO(
      this->get_logger(),
      "%s change_state service is not ready yet.",
      node_name.c_str()
    );

    return;
  }
  
  auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
  request->transition.id = transition;

  node.update_pending = true;

  client->async_send_request(
    request,
    [this, node_name](rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture future)
    {
      managed_nodes_[node_name].update_pending = false;

      if (!future.get()->success)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "Error transitioning %s state",
          node_name.c_str()
        );
      }
      else
      {
        managed_nodes_[node_name].last_transition = std::chrono::steady_clock::now();
      }
    }
  );
}

void IntegrationManager::management_callback()
{
  for (const auto & node : managed_node_names_)
  {
    request_state(node);
  }
}

void IntegrationManager::evaluate_node(const std::string & node_name)
{
  auto & node = managed_nodes_[node_name];
  auto current_state = node.current_state;

  switch(current_state)
  {
    case State::PRIMARY_STATE_UNCONFIGURED:
      request_transition(node_name, Transition::TRANSITION_CONFIGURE);
      break;
    case State::PRIMARY_STATE_INACTIVE:
      if (node.diagnostic_level == DiagnosticStatus::OK)
      {
        request_transition(node_name, Transition::TRANSITION_ACTIVATE);
      }
      else if (
        node.diagnostic_level == DiagnosticStatus::ERROR &&
        node.last_transition < node.last_diagnostic
      )
      {
        request_transition(node_name, Transition::TRANSITION_CLEANUP);
      }
      break;
    case State::PRIMARY_STATE_ACTIVE:
      if (
        node.diagnostic_level == DiagnosticStatus::ERROR &&
        node.last_transition < node.last_diagnostic
      )
      {
        request_transition(node_name, Transition::TRANSITION_DEACTIVATE);
      }
      break;
    default:
      break;
  }
}

const char* IntegrationManager::to_string(const uint8_t state)
{
  switch (state)
    {
      case lifecycle_msgs::msg::State::PRIMARY_STATE_UNKNOWN:
        return "Unknown";
      case lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED:
        return "Unconfigured";
      case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
        return "Inactive";
      case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
        return "Active";
      case lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED:
        return "Finalized";
      case lifecycle_msgs::msg::State::TRANSITION_STATE_CONFIGURING:
        return "Configuring";
      case lifecycle_msgs::msg::State::TRANSITION_STATE_CLEANINGUP:
        return "Cleaning Up";
      case lifecycle_msgs::msg::State::TRANSITION_STATE_SHUTTINGDOWN:
        return "Shutting Down";
      case lifecycle_msgs::msg::State::TRANSITION_STATE_ACTIVATING:
        return "Activating";
      case lifecycle_msgs::msg::State::TRANSITION_STATE_DEACTIVATING:
        return "Deactivating";
      case lifecycle_msgs::msg::State::TRANSITION_STATE_ERRORPROCESSING:
        return "Error Processing";
    }

    return "Unknown State"; 
}

void IntegrationManager::diagnosticCallback(
  const std::shared_ptr<diagnostic_msgs::msg::DiagnosticArray> msg
)
{
  for (const auto & status : msg->status)
  {
    auto node_name = status.name;
    managed_nodes_[node_name].diagnostic_level = status.level;
    managed_nodes_[node_name].last_diagnostic = std::chrono::steady_clock::now();
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<IntegrationManager>(rclcpp::NodeOptions{});
  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
