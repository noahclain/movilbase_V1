#include <memory>
#include <string>

#include <std_srvs/srv/trigger.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int16.hpp"

#include "movbase2loc_msgs/srv/emergency_management.hpp"

namespace launchpad_communication {
class LaunchpadCommunication : public rclcpp::Node {
 public:
  LaunchpadCommunication() : Node("launchpad_communication") {
    // Set default log level to DEBUG
    if (rcutils_logging_set_logger_level(this->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG) != RCUTILS_RET_OK) {
      RCLCPP_WARN(this->get_logger(), "Failed to set logger level to DEBUG");
    }
    
    RCLCPP_INFO(this->get_logger(), "LaunchpadCommunication node starting...");
    
    // Publisher to "/Launchpad/command"
    publisher_launchpad_command_ = this->create_publisher<std_msgs::msg::UInt16>("/Launchpad/command", 100);
    RCLCPP_DEBUG(this->get_logger(), "Created publisher for /Launchpad/command");

    // Subscriber to "/Launchpad/response"
    subscriber_launchpad_response_ = this->create_subscription<std_msgs::msg::UInt16>(
        "/Launchpad/response", 100,
        std::bind(&LaunchpadCommunication::launchpadResponseCallback, this, std::placeholders::_1));
    RCLCPP_DEBUG(this->get_logger(), "Created subscriber for /Launchpad/response");

    // Service client for emergency management
    service_emergency_management_ =
        this->create_client<movbase2loc_msgs::srv::EmergencyManagement>("/emergencyManagementService");
    RCLCPP_DEBUG(this->get_logger(), "Created emergency management service client");

    // Service server for resetting the Launchpad
    service_reset_launchpad_ = this->create_service<std_srvs::srv::Trigger>(
        "/resetLaunchpadService",
        std::bind(&LaunchpadCommunication::resetLaunchpadCallback, this, std::placeholders::_1, std::placeholders::_2));

    // Service server for shutting down the Launchpad
    service_shutdown_launchpad_ = this->create_service<std_srvs::srv::Trigger>(
        "/shutdownLaunchpadService", std::bind(&LaunchpadCommunication::shutdownLaunchpadCallback, this,
                                               std::placeholders::_1, std::placeholders::_2));

    // Wait for the emergency management service to be available
    RCLCPP_INFO(this->get_logger(), "Waiting for emergency management service...");
    while (!service_emergency_management_->wait_for_service(std::chrono::seconds(1))) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
        exit(0);
      }
      RCLCPP_DEBUG(this->get_logger(), "Emergency management service not available, waiting again...");
    }
    RCLCPP_INFO(this->get_logger(), "Emergency management service found!");

    // Register the emergency in the Emergency Manager with the action to stop the control
    auto emergency_request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();
    emergency_request->emergency_id = movbase2loc_msgs::srv::EmergencyManagement::Request::REGISTER;
    emergency_request->emergency_action = movbase2loc_msgs::srv::EmergencyManagement::Request::STOPED;

    auto future = service_emergency_management_->async_send_request(emergency_request);
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      auto response = future.get();
      emergency_ID_ = response->emergency_id;
      RCLCPP_INFO(this->get_logger(), "Emergency registered with ID: %d", emergency_ID_);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to register emergency!");
      rclcpp::shutdown();
    }

    // Set the emergency to stop control until the Launchpad is configured
    RCLCPP_INFO(this->get_logger(), "Setting emergency to stop control until Launchpad is configured");
    if (!callEmergencyServiceSync(emergency_ID_, movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to set emergency");
      rclcpp::shutdown();
    }
    emergency_ = true;
    RCLCPP_DEBUG(this->get_logger(), "Emergency state set to true");

    // parameters
    this->declare_parameter<std::string>("model", "");
    std::string raw_model = this->get_parameter("model").as_string();
    
    // Support both ROS1 and ROS2 parameter formats
    if (raw_model == "omnidirectional" || raw_model == "omni") {
      model_ = "omni";
    } else if (raw_model == "differential" || raw_model == "diff") {
      model_ = "diff";
    } else {
      RCLCPP_ERROR(this->get_logger(), "Invalid model parameter: '%s'. Expected 'omni'/'omnidirectional' or 'diff'/'differential'", raw_model.c_str());
      rclcpp::shutdown();
      return;
    }
    
    RCLCPP_INFO(this->get_logger(), "Configured for model: %s (from parameter: %s)", model_.c_str(), raw_model.c_str());
  }

  ~LaunchpadCommunication() {}

 private:
  // Define the constants used, e.g., COMMAND_NONE, RESPONSE_SETUP_MODEL_WAITING, etc.
  static constexpr uint16_t COMMAND_NONE = 0x0U;
  static constexpr uint16_t COMMAND_MODEL_OMNIDIRECTIONAL_MASK = 0x1U;
  static constexpr uint16_t COMMAND_MODEL_DIFFERENTIAL_MASK = 0x2U;
  static constexpr uint16_t COMMAND_RESET = 0x4U;
  static constexpr uint16_t COMMAND_SHUTDOWN = 0x8U;

  static constexpr uint16_t RESPONSE_SETUP_MODEL_WAITING = 0x1U;
  static constexpr uint16_t RESPONSE_SETUP_MODEL_COMPLETE = 0x2U;
  static constexpr uint16_t RESPONSE_FAULT_OCCURRED = 0x4U;
  static constexpr uint16_t RESPONSE_LOST_CONNECTION = 0x8U;
  static constexpr uint16_t RESPONSE_WAITING_RESET = 0x10U;
  static constexpr uint16_t RESPONSE_RESET_FINISHED = 0x20U;
  static constexpr uint16_t RESPONSE_SHUTDOWN_FINISHED = 0x40U;

  // Publishers and subscribers
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr publisher_launchpad_command_;
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr subscriber_launchpad_response_;

  // Service client and servers
  rclcpp::Client<movbase2loc_msgs::srv::EmergencyManagement>::SharedPtr service_emergency_management_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_reset_launchpad_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_shutdown_launchpad_;

  // Variables
  std::string model_;
  bool emergency_;
  int emergency_ID_;

  // Synchronous helper function for initialization (when node is not spinning yet)
  bool callEmergencyServiceSync(int emergency_id, int emergency_action) {
    const char* action_str = (emergency_action == movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY) ? "SET" : "CLEAR";
    RCLCPP_DEBUG(this->get_logger(), "Calling emergency service (sync): %s emergency ID %d", action_str, emergency_id);
    
    auto emergency_request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();
    emergency_request->emergency_id = emergency_id;
    emergency_request->emergency_action = emergency_action;

    auto future = service_emergency_management_->async_send_request(emergency_request);

    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_DEBUG(this->get_logger(), "Emergency service call successful: %s emergency ID %d", action_str, emergency_id);
      return true;
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to call emergency management service for %s emergency ID %d", action_str, emergency_id);
      return false;
    }
  }

  // Asynchronous helper function for use in callbacks (when node is already spinning)
  void callEmergencyServiceAsync(int emergency_id, int emergency_action) {
    const char* action_str = (emergency_action == movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY) ? "SET" : "CLEAR";
    RCLCPP_DEBUG(this->get_logger(), "Calling emergency service (async): %s emergency ID %d", action_str, emergency_id);
    
    auto emergency_request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();
    emergency_request->emergency_id = emergency_id;
    emergency_request->emergency_action = emergency_action;

    // Use async callback to avoid executor conflicts
    auto callback = [this, action_str, emergency_id, emergency_action](rclcpp::Client<movbase2loc_msgs::srv::EmergencyManagement>::SharedFuture future) {
      try {
        auto response = future.get();
        RCLCPP_DEBUG(this->get_logger(), "Emergency service call successful: %s emergency ID %d", action_str, emergency_id);
        
        // Update emergency state
        if (emergency_action == movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY) {
          emergency_ = true;
          RCLCPP_INFO(this->get_logger(), "Emergency activated - robot control stopped");
        } else if (emergency_action == movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY) {
          emergency_ = false;
          RCLCPP_INFO(this->get_logger(), "Emergency cleared - robot control system ready");
        }
      } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to call emergency management service for %s emergency ID %d: %s", action_str, emergency_id, e.what());
      }
    };
    
    service_emergency_management_->async_send_request(emergency_request, callback);
  }

  // Callback functions
  void launchpadResponseCallback(const std_msgs::msg::UInt16::SharedPtr msg) {
    RCLCPP_DEBUG(this->get_logger(), "Received Launchpad response: 0x%04X", msg->data);
    auto msg_out = std_msgs::msg::UInt16();
    msg_out.data = COMMAND_NONE;

    // Check if Launchpad is already configured and ready (sends 0)
    if (msg->data == COMMAND_NONE && emergency_) {
      RCLCPP_INFO(this->get_logger(), "Launchpad already configured and ready - skipping handshake validation");
      // Clear emergency asynchronously since Launchpad is ready to receive torques
      callEmergencyServiceAsync(emergency_ID_, movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY);
      return;
    }

    // Configuration of the locomotion system in the Launchpad
    if (msg->data & RESPONSE_SETUP_MODEL_WAITING) {
      RCLCPP_INFO(this->get_logger(), "Launchpad waiting for model configuration");
      
      if (model_ == "omni") {
        msg_out.data |= COMMAND_MODEL_OMNIDIRECTIONAL_MASK;
        RCLCPP_INFO(this->get_logger(), "Configuring Launchpad for omnidirectional model");
        publisher_launchpad_command_->publish(msg_out);
        RCLCPP_DEBUG(this->get_logger(), "Sent command: 0x%04X", msg_out.data);
      } else if (model_ == "diff") {
        msg_out.data |= COMMAND_MODEL_DIFFERENTIAL_MASK;
        RCLCPP_INFO(this->get_logger(), "Configuring Launchpad for differential model");
        publisher_launchpad_command_->publish(msg_out);
        RCLCPP_DEBUG(this->get_logger(), "Sent command: 0x%04X", msg_out.data);
      } else {
        RCLCPP_WARN(this->get_logger(), "Unknown model '%s', not configuring Launchpad", model_.c_str());
      }
    }

    // Configuration complete
    if (msg->data & RESPONSE_SETUP_MODEL_COMPLETE) {
      RCLCPP_INFO(this->get_logger(), "Launchpad model configuration complete!");
      // Clear emergency asynchronously
      callEmergencyServiceAsync(emergency_ID_, movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY);
    }

    if (msg->data & RESPONSE_FAULT_OCCURRED) {
      RCLCPP_ERROR(this->get_logger(), "FAULT DETECTED on Launchpad! Setting emergency stop");
      // Set emergency asynchronously
      callEmergencyServiceAsync(emergency_ID_, movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);
    }

    if (msg->data & RESPONSE_LOST_CONNECTION) {
      RCLCPP_ERROR(this->get_logger(), "LOST CONNECTION to Launchpad! Setting emergency stop");
      // Set emergency asynchronously
      callEmergencyServiceAsync(emergency_ID_, movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);
    }

    if (msg->data & RESPONSE_SHUTDOWN_FINISHED) {
      // Inform that shutdown has finished
      RCLCPP_INFO(this->get_logger(), "Launchpad shutdown completed.");
    }

    if (msg->data & RESPONSE_WAITING_RESET) {
      // Inform that reset is waiting
      RCLCPP_INFO(this->get_logger(),
                  "Waiting to reset the Launchpad. Use the service /resetLaunchpadService to proceed.");
    }

    if (msg->data & RESPONSE_RESET_FINISHED) {
      RCLCPP_INFO(this->get_logger(), "Launchpad reset completed!");
      // Clear emergency asynchronously
      callEmergencyServiceAsync(emergency_ID_, movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY);
    }
  }

  bool resetLaunchpadCallback(__attribute__((unused)) const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                              std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    RCLCPP_INFO(this->get_logger(), "Reset service called - sending reset command to Launchpad");
    auto msg_out = std_msgs::msg::UInt16();
    msg_out.data = COMMAND_RESET;
    publisher_launchpad_command_->publish(msg_out);
    RCLCPP_DEBUG(this->get_logger(), "Sent reset command: 0x%04X", msg_out.data);
    response->message = "Sending reset message to the Launchpad...";
    response->success = true;
    return true;
  }

  bool shutdownLaunchpadCallback(__attribute__((unused)) const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    RCLCPP_INFO(this->get_logger(), "Shutdown service called - sending shutdown command to Launchpad");
    auto msg_out = std_msgs::msg::UInt16();
    msg_out.data = COMMAND_SHUTDOWN;
    publisher_launchpad_command_->publish(msg_out);
    RCLCPP_DEBUG(this->get_logger(), "Sent shutdown command: 0x%04X", msg_out.data);
    response->message = "Sending shutdown message to the Launchpad...";
    response->success = true;
    return true;
  }
};
}  // namespace launchpad_communication

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<launchpad_communication::LaunchpadCommunication>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return EXIT_SUCCESS;
}
