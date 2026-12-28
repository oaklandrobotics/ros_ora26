#include "../include/imu_interface.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using State = rclcpp_lifecycle::State;

ImuInterface::ImuInterface(const rclcpp::NodeOptions& options) : LifecycleNode("imu_interface", options)
{
  // Add a parameter for non-standard can interface
  this->declare_parameter("can_interface", can_intf_name_);
  this->declare_parameter("imu_topic", imu_topic_);
  this->declare_parameter("imu_frame", imu_frame_);

  initialize_imu_cov();

  // Initialize diagnostics
  diag_publisher_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    this,
    diagnostic_topic_,
    10
  );

  diagnostic_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(1000),
    [this]()
    {
      diagnosticCallback();
    }
  );
}

ImuInterface::~ImuInterface()
{
  if (!stop_worker())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue stopping worker..."
    );
  }
  if (!release_resources())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue releasing resources..."
    );
  }
}

CallbackReturn ImuInterface::on_configure(const State &)
{
  // Read parameters
  can_intf_name_ = this->get_parameter("can_interface").as_string();
  imu_topic_ = this->get_parameter("imu_topic").as_string();
  imu_frame_ = this->get_parameter("imu_frame").as_string();

  RCLCPP_INFO(
    this->get_logger(),
    "Configuring using the %s interface...",
    can_intf_name_.c_str()
  );

  RCLCPP_INFO(
    this->get_logger(),
    "Publishing to the %s topic using the %s frame",
    imu_topic_.c_str(), imu_frame_.c_str()
  );

  // Create publisher for IMU
  imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
    imu_topic_,
    10
  );

  imu_msg_.header.frame_id = imu_frame_;

  RCLCPP_INFO(
    this->get_logger(),
    "Created IMU publisher on %s",
    imu_topic_.c_str()
  );

  // Set up subscription
  robot_state_subscriber_ = this->create_subscription<ora_interfaces::msg::RobotState>(
    "robot_state",
    10,
    [this](
      const std::shared_ptr<ora_interfaces::msg::RobotState> msg
    )
    {
      robotStateCallback(msg);
    }
  );

  // Initialize can interface
  if (!can_intf_.init(can_intf_name_,
                      &event_loop_,
                      std::bind(&ImuInterface::on_can_msg, this, _1),
                      std::bind(&ImuInterface::on_can_err, this, _1)
                    ))
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Failed to initialize SocketCAN on %s",
      can_intf_name_.c_str()
    );

    imu_publisher_.reset();
    robot_state_subscriber_.reset();

    return CallbackReturn::FAILURE;
  }

  sock_err_.store(0);

  RCLCPP_INFO(
    this->get_logger(),
    "Initialized SocketCAN on %s",
    can_intf_name_.c_str()
  );

  RCLCPP_INFO(
    this->get_logger(),
    "Successfully configured"
  );

  return CallbackReturn::SUCCESS;
}

CallbackReturn ImuInterface::on_activate(const State & state)
{
  RCLCPP_INFO(
    this->get_logger(),
    "Activating..."
  );

  LifecycleNode::on_activate(state);

  RCLCPP_INFO(
    this->get_logger(),
    "Spinning IO event loop thread..."
  );

  event_loop_.prepare_run();

  // Flush interface and reset flags
  can_intf_.discard_pending_frames();
  imu_data_flags_ = 0;

  event_loop_worker_ = std::thread(&EpollEventLoop::run, &this->event_loop_);

  // Nothing needed to activate the controller or node at the moment
  // Could possibly send a message to move controller out of low power mode here?

  RCLCPP_INFO(
    this->get_logger(),
    "Successfully activated"
  );

  return CallbackReturn::SUCCESS;
}

CallbackReturn ImuInterface::on_deactivate(const State & state)
{
  RCLCPP_INFO(
    this->get_logger(),
    "Deactivating..."
  );

  if (!stop_worker())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue stopping worker..."
    );
  }

  // Nothing needed to deactivate the controller or node at the moment
  // Could possibly send a message to move controller into low power mode here?

  LifecycleNode::on_deactivate(state);

  RCLCPP_INFO(
    this->get_logger(),
    "Successfully deactivated"
  );

  return CallbackReturn::SUCCESS;
}

CallbackReturn ImuInterface::on_cleanup(const State &)
{
  RCLCPP_INFO(
    this->get_logger(),
    "Cleaning up..."
  );

  if (!stop_worker())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue stopping worker..."
    );
  }
  if (!release_resources())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue releasing resources..."
    );
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn ImuInterface::on_shutdown(const State &)
{
  RCLCPP_INFO(
    this->get_logger(),
    "Shutting down interface..."
  );

  if (!stop_worker())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue stopping worker..."
    );
  }
  if (!release_resources())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue releasing resources..."
    );
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Successful shutdown"
  );

  return CallbackReturn::SUCCESS;
}

CallbackReturn ImuInterface::on_error(const State &)
{
  RCLCPP_WARN(
    this->get_logger(),
    "An error occurred during operation, resetting interface..."
  );

  if (!stop_worker())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue stopping worker..."
    );
  }
  if (!release_resources())
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Issue releasing resources..."
    );
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Successful recovery, returning to 'Unconfigured' State"
  );

  return CallbackReturn::SUCCESS;
}

void ImuInterface::initialize_imu_cov()
{
  // Initialize to 0
  for (int i = 0; i < k_cov_1d_array_size; i++)
  {
    imu_msg_.linear_acceleration_covariance[i] = 0.0;
    imu_msg_.angular_velocity_covariance[i] = 0.0;
    imu_msg_.orientation_covariance[i] = 0.0;
  }

  // Setting the variance indices to the proper weight
  imu_msg_.linear_acceleration_covariance[k_x_variance_index] = k_accel_cov_diag.x;
  imu_msg_.linear_acceleration_covariance[k_y_variance_index] = k_accel_cov_diag.y;
  imu_msg_.linear_acceleration_covariance[k_z_variance_index] = k_accel_cov_diag.z;

  imu_msg_.angular_velocity_covariance[k_x_variance_index] = k_gyro_cov_diag.x;
  imu_msg_.angular_velocity_covariance[k_y_variance_index] = k_gyro_cov_diag.y;
  imu_msg_.angular_velocity_covariance[k_z_variance_index] = k_gyro_cov_diag.z;

  imu_msg_.orientation_covariance[k_x_variance_index] = k_orient_cov_diag.x;
  imu_msg_.orientation_covariance[k_y_variance_index] = k_orient_cov_diag.y;
  imu_msg_.orientation_covariance[k_z_variance_index] = k_orient_cov_diag.z;
}

bool ImuInterface::stop_worker()
{
  // Stop event loop and join thread if thread is running
  if (event_loop_worker_.joinable())
  {
    event_loop_.stop_loop();
    event_loop_worker_.join();
  }

  return (!event_loop_worker_.joinable());
}

bool ImuInterface::release_resources()
{
  // Worker must be stopped to release resourcess
  stop_worker();

  can_intf_.deinit();

  if (imu_publisher_)
  {
    imu_publisher_.reset();
  }
  if (robot_state_subscriber_)
  {
    robot_state_subscriber_.reset();
  }

  return true;
}

void ImuInterface::on_can_msg(const can_frame& frame)
{
  // Check for invalid frames
  if (frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG))
  {
    return;
  }

  // Isolate information from the CAN frame
  const uint16_t can_id = static_cast<uint16_t>(frame.can_id) & CAN_SFF_MASK;
  const uint8_t dlc = static_cast<uint8_t>(frame.can_dlc);

  // Check that received message is valid for IMU
  if (
    (can_id < esp::can::IMU_ACCELERATION_DATA_XY_CAN_ID)
    || (can_id > esp::can::IMU_QUATERNION_DATA_YZ_CAN_ID)
    || (dlc != 8)
  )
  {
    return;
  }

  // Reconstruct data frames
  const uint32_t data_1 = (
    (static_cast<uint32_t>(frame.data[3]) << 24) |
    (static_cast<uint32_t>(frame.data[2]) << 16) |
    (static_cast<uint32_t>(frame.data[1]) << 8) |
    (static_cast<uint32_t>(frame.data[0]) << 0)
  );
  const uint32_t data_2 = (
    (static_cast<uint32_t>(frame.data[7]) << 24) |
    (static_cast<uint32_t>(frame.data[6]) << 16) |
    (static_cast<uint32_t>(frame.data[5]) << 8) |
    (static_cast<uint32_t>(frame.data[4]) << 0)
  );

  float float_1;
  float float_2;

  std::memcpy(&float_1, &data_1, sizeof(float_1));
  std::memcpy(&float_2, &data_2, sizeof(float_2));

  switch (can_id)
  {
    case esp::can::IMU_ACCELERATION_DATA_XY_CAN_ID:
      imu_msg_.linear_acceleration.x = float_1;
      imu_msg_.linear_acceleration.y = float_2;

      imu_data_flags_ |= 0b000001;
      break;

    case esp::can::IMU_ACCELERATION_DATA_Z_CAN_ID:
      imu_msg_.linear_acceleration.z = float_1;

      imu_data_flags_ |= 0b000010;
      break;

    case esp::can::IMU_GYROSCOPIC_DATA_XY_CAN_ID:
      imu_msg_.angular_velocity.x = float_1;
      imu_msg_.angular_velocity.y = float_2;

      imu_data_flags_ |= 0b000100;
      break;

    case esp::can::IMU_GYROSCOPIC_DATA_Z_CAN_ID:
      imu_msg_.angular_velocity.z = float_1;

      imu_data_flags_ |= 0b001000;
      break;

    case esp::can::IMU_QUATERNION_DATA_WX_CAN_ID:
      imu_msg_.orientation.w = float_1;
      imu_msg_.orientation.x = float_2;

      imu_data_flags_ |= 0b010000;
      break;

    case esp::can::IMU_QUATERNION_DATA_YZ_CAN_ID:
      imu_msg_.orientation.y = float_1;
      imu_msg_.orientation.z = float_2;

      imu_data_flags_ |= 0b100000;
      break;
  }

  // If the IMU data flags are all set, send off the IMU message
  if (imu_data_flags_ == 0b111111)
  {
    publish_imu_message();
    imu_data_flags_ = 0;
  }
}

void ImuInterface::on_can_err(const int sock_err)
{
  RCLCPP_WARN(
    this->get_logger(),
    "Encountered a socket error (%i) on %s: %s",
    sock_err, can_intf_name_.c_str(), std::strerror(sock_err)
  );

  sock_err_.store(sock_err);
}

bool ImuInterface::send_can_msg(const can_frame& frame)
{
  return can_intf_.send_can_frame(frame);
}

void ImuInterface::send_robot_state()
{
  can_frame robot_state_frame {}; // 0 initialize frame
  robot_state_frame.can_id = static_cast<canid_t>(esp::can::ROBOT_STATE_MICRO_CAN_ID);
  robot_state_frame.can_dlc = 8;
  robot_state_frame.data[7] = static_cast<uint8_t>(robot_state_.autonomous_state);
  robot_state_frame.data[6] = static_cast<uint8_t>(robot_state_.estop_state);

  if (!send_can_msg(robot_state_frame))
  {
    RCLCPP_WARN(
      this->get_logger(),
      "Could not send robot state over CAN bus."
    );
  }
}

void ImuInterface::publish_imu_message()
{
  // Update timestamp on message header
  imu_msg_.header.stamp = this->get_clock()->now();

  // Publish message
  imu_publisher_->publish(imu_msg_);
}

void ImuInterface::diagnosticCallback()
{
  auto diag_array = diagnostic_msgs::msg::DiagnosticArray();
  auto diag_status = diagnostic_msgs::msg::DiagnosticStatus();
  diag_status.name = "imu_interface";
  diag_status.hardware_id = can_intf_name_;
  auto sock_err = sock_err_.load();

  if (sock_err != 0)
  {
    diag_status.message = "Hardware interface is broken!";
    diag_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;

    auto keyVal = diagnostic_msgs::msg::KeyValue();
    keyVal.key = "socket error";
    keyVal.value = "(" + std::to_string(sock_err) + "): " + std::strerror(sock_err);
    diag_status.values.push_back(keyVal);
  }
  else
  {
    switch (this->get_current_state().id())
    {
      case lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED:
        diag_status.message = "Not initialized";
        diag_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        break;
      case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
        diag_status.message = "Configured, not operating";
        diag_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        break;
      case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
        // TODO: Add diagnostics for stale IMU messages
        diag_status.message = "Operating normally";
        diag_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        break;
      default:
        diag_status.message = "imu_interface is in an unknown lifecycle state!";
        diag_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    }
  }

  diag_array.status.push_back(diag_status);
  diag_publisher_->publish(diag_array);
}

void ImuInterface::robotStateCallback(
  const std::shared_ptr<ora_interfaces::msg::RobotState> msg
)
{
  robot_state_.autonomous_state = msg->autonomous_state;
  robot_state_.estop_state = msg->estop_state;

  if (this->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    send_robot_state();
  }
  else
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Not sending robot state over %s as interface is not in the \"ACTIVE\" state.",
      can_intf_name_.c_str()
    );
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ImuInterface>(rclcpp::NodeOptions{});
  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}

