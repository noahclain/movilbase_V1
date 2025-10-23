#include <chrono>
#include <movbase2loc_msgs/msg/ultrasonic.hpp>
#include <movbase2loc_msgs/srv/emergency_management.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/rclcpp.hpp>

#define MIN_EVENTS 3  ///< Mìnima cantidad de eventos para la detección
#define TIME_SLEEP 5  ///< Tiempo mìnimo de detención

class UltrasonicScan : public rclcpp::Node {
 public:
  UltrasonicScan() : Node("ultrasonic_scan") {
    // Set default log level to INFO (avoid verbose RCL logs)
    if (rcutils_logging_set_logger_level(this->get_logger().get_name(), RCUTILS_LOG_SEVERITY_INFO) != RCUTILS_RET_OK) {
      RCLCPP_WARN(this->get_logger(), "Failed to set logger level to INFO");
    }
    
    RCLCPP_INFO(this->get_logger(), "UltrasonicScan node starting...");
    
    ultrasonics_suscriber_ = this->create_subscription<movbase2loc_msgs::msg::Ultrasonic>(
        "/sensors/ultrasonics", 100, std::bind(&UltrasonicScan::ultrasonicsCallback, this, std::placeholders::_1));
    RCLCPP_DEBUG(this->get_logger(), "Created subscription to /sensors/ultrasonics");

    service_emergency_management_ =
        this->create_client<movbase2loc_msgs::srv::EmergencyManagement>("/emergencyManagementService");
    RCLCPP_DEBUG(this->get_logger(), "Created emergency management service client");

    this->declare_parameter("Ultrasonic.min_distance", 0.0);
    min_dist_ = this->get_parameter("Ultrasonic.min_distance").as_double();
    RCLCPP_INFO(this->get_logger(), "Minimum obstacle distance set to: %.2f", min_dist_);

    obstacle_state_ = false;

    obstacle_event_[0] = 0;
    obstacle_event_[1] = 0;
    obstacle_event_[2] = 0;

    // Registra la emergencia en el Emergency Manager con la acción de pausar el control
    auto request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

    request->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::REGISTER);
    request->set__emergency_id(movbase2loc_msgs::srv::EmergencyManagement::Request::STOPED);

    auto result = service_emergency_management_->async_send_request(request);

    RCLCPP_INFO(this->get_logger(), "Registering ultrasonic emergency with emergency manager...");
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      emergency_ID_ = result.get()->emergency_id;
      RCLCPP_INFO(this->get_logger(), "Ultrasonic emergency registered with ID: %d", emergency_ID_);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to register ultrasonic emergency");
      rclcpp::shutdown();
    }
  }

 private:
  rclcpp::Subscription<movbase2loc_msgs::msg::Ultrasonic>::SharedPtr ultrasonics_suscriber_;
  rclcpp::Client<movbase2loc_msgs::srv::EmergencyManagement>::SharedPtr service_emergency_management_;

  double min_dist_;            ///< Distancia mínima para la detección de obstáculos
  bool obstacle_state_;        ///< Estado de la detección de obtáculos
  uint8_t obstacle_event_[3];  ///< Contador de eventos de detección de obtáculos
  uint8_t emergency_ID_;       ///< ID de la emergencia debida a la detección de obtáculos

  void ultrasonicsCallback(const movbase2loc_msgs::msg::Ultrasonic::SharedPtr msg) {
    RCLCPP_DEBUG(this->get_logger(), "Ultrasonic readings - Back: %.2f, Left: %.2f, Right: %.2f", 
                 msg->back, msg->left, msg->right);
    
    // BACK
    if (msg->back < min_dist_) {
      // Aumenta el contador de eventos
      obstacle_event_[0]++;
      RCLCPP_DEBUG(this->get_logger(), "Back obstacle event count: %d (distance: %.2f)", obstacle_event_[0], msg->back);
      if (obstacle_event_[0] >= MIN_EVENTS) {
        // Obstáculo detectado
        obstacle_state_ = true;
        RCLCPP_WARN(this->get_logger(), "BACK obstacle detected! Distance: %.2f", msg->back);
      }
    } else {
      // Resetea el contador de eventos
      if (obstacle_event_[0] > 0) {
        RCLCPP_DEBUG(this->get_logger(), "Back obstacle cleared, resetting event count");
      }
      obstacle_event_[0] = 0;
    }

    // LEFT
    if (msg->left < min_dist_) {
      // Aumenta el contador de eventos
      obstacle_event_[1]++;
      RCLCPP_DEBUG(this->get_logger(), "Left obstacle event count: %d (distance: %.2f)", obstacle_event_[1], msg->left);
      if (obstacle_event_[1] >= MIN_EVENTS) {
        // Obstáculo detectado
        obstacle_state_ = true;
        RCLCPP_WARN(this->get_logger(), "LEFT obstacle detected! Distance: %.2f", msg->left);
      }
    } else {
      // Resetea el contador de eventos
      if (obstacle_event_[1] > 0) {
        RCLCPP_DEBUG(this->get_logger(), "Left obstacle cleared, resetting event count");
      }
      obstacle_event_[1] = 0;
    }

    // RIGHT
    if (msg->right < min_dist_) {
      // Aumenta el contador de eventos
      obstacle_event_[2]++;
      RCLCPP_DEBUG(this->get_logger(), "Right obstacle event count: %d (distance: %.2f)", obstacle_event_[2], msg->right);
      if (obstacle_event_[2] >= MIN_EVENTS) {
        // Obstáculo detectado
        obstacle_state_ = true;
        RCLCPP_WARN(this->get_logger(), "RIGHT obstacle detected! Distance: %.2f", msg->right);
      }
    } else {
      // Resetea el contador de eventos
      if (obstacle_event_[2] > 0) {
        RCLCPP_DEBUG(this->get_logger(), "Right obstacle cleared, resetting event count");
      }
      obstacle_event_[2] = 0;
    }

    // Si el obstáculo aún no había sido detectado, cambia el estado
    if (obstacle_state_) {
      RCLCPP_ERROR(this->get_logger(), "OBSTACLE DETECTED! Setting emergency stop for %d seconds", TIME_SLEEP);
      
      // Setea la emergencia en el Emergency Manager
      auto request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();
      request->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);
      request->set__emergency_id(emergency_ID_);

      auto result = service_emergency_management_->async_send_request(request);
      RCLCPP_DEBUG(this->get_logger(), "Emergency stop request sent to emergency manager");

      RCLCPP_INFO(this->get_logger(), "Robot stopped due to obstacle - waiting %d seconds...", TIME_SLEEP);

      rclcpp::sleep_for(std::chrono::seconds(TIME_SLEEP));

      // Limpia el obstáculo
      obstacle_state_ = false;
      RCLCPP_INFO(this->get_logger(), "Wait period finished - clearing emergency");

      request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();
      request->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY);
      request->set__emergency_id(emergency_ID_);

      result = service_emergency_management_->async_send_request(request);
      RCLCPP_DEBUG(this->get_logger(), "Emergency clear request sent to emergency manager");

      RCLCPP_INFO(this->get_logger(), "Emergency cleared - robot can resume operation");
    }
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UltrasonicScan>();

  rclcpp::spin(node);

  return EXIT_SUCCESS;
}