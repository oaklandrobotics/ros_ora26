#include "../include/integration_manager.hpp"

IntegrationManager::IntegrationManager() : Node("integration_manager")
{
  this->declare_parameter("managed_node_names", {});

  managed_node_names_ = this->get_parameter("waypoints_file").as_string().as_string_array();
}
