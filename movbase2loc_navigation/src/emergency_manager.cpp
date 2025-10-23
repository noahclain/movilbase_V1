#include <movbase2loc_msgs/srv/emergency_management.hpp>
#include <movbase2loc_msgs/srv/set_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>

using namespace std;

struct Emergency {
  uint8_t action;
  bool state;
};

class EmergencyManager : public rclcpp::Node {
 public:
  EmergencyManager() : Node("emergency_manager") {
    client_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    set_state_service_ = this->create_client<movbase2loc_msgs::srv::SetState>(
        "/setStateService", rmw_qos_profile_services_default, client_cb_group_);

    if (!set_state_service_->wait_for_service()) {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "set state service not available.");
      return;
    }

    // Service server in its own separate callback group
    server_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_emergency_ = this->create_service<movbase2loc_msgs::srv::EmergencyManagement>(
        "/emergencyManagementService",
        std::bind(&EmergencyManager::emergencyManagementCallback, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, server_cb_group_);

    emergencies_.reserve(10);
    number_of_emergencies_ = 0;

    forced_emergency_ = false;
  }

 private:
  rclcpp::Client<movbase2loc_msgs::srv::SetState>::SharedPtr set_state_service_;
  rclcpp::Service<movbase2loc_msgs::srv::EmergencyManagement>::SharedPtr service_emergency_;
  vector<Emergency> emergencies_;  ///< Registro de emergencias
  uint8_t number_of_emergencies_;  ///< Número de emergencias registradas
  bool forced_emergency_;          ///< Emergencia forzada
  rclcpp::CallbackGroup::SharedPtr client_cb_group_;  ///< Callback group for service client
  rclcpp::CallbackGroup::SharedPtr server_cb_group_;  ///< Callback group for service server

  /**
   * Registra las emergencias y sus estados y determina el estado del control.
   * Para la determinación del estado del control se utiliza la siguiente lógica:
   * - El control está en funcionamiento a menos que ocurra cualquiera de las emergencias
   * - Si ocurre una o varias emergencias cuya acción es la pausa del control, el control se pausará
   * - Si ocurre una o varias emergencias cuya acción es la detención del control, el control se detendrá
   * - Si ocurren emergencias con distintas acciones, se tomará como prioritaria la detención del control
   */
  bool emergencyManagementCallback(
      const std::shared_ptr<movbase2loc_msgs::srv::EmergencyManagement_Request> request,
      const std::shared_ptr<movbase2loc_msgs::srv::EmergencyManagement::Response> response) {
    if (request->emergency_id == request->REGISTER) {
      registerEmergency(request);
      // Responde con el ID de la emergencia
      response->set__emergency_id(emergencies_.size());
    } else if (request->emergency_id == request->FORCE_STOP) {
      // Fuerza el estado
      forced_emergency_ = true;

      auto set_state_req = std::make_shared<movbase2loc_msgs::srv::SetState::Request>();

      set_state_req->set__control_state(movbase2loc_msgs::srv::SetState::Request::STOPED);

      auto result = set_state_service_->async_send_request(set_state_req);
      auto status = result.wait_for(std::chrono::milliseconds(1000));

      if (status == std::future_status::ready) {
        RCLCPP_DEBUG(rclcpp::get_logger("emergency_manager"), 
                     "Force stop state successfully set");
      } else if (status == std::future_status::timeout) {
        RCLCPP_ERROR(rclcpp::get_logger("emergency_manager"), 
                     "Timeout setting force stop state");
        return false;
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("emergency_manager"), 
                     "Failed to set force stop state");
        return false;
      }
    } else if (request->emergency_id == request->FORCE_PAUSE) {
      // Fuerza el estado
      forced_emergency_ = true;

      auto set_state_req = std::make_shared<movbase2loc_msgs::srv::SetState::Request>();

      set_state_req->set__control_state(movbase2loc_msgs::srv::SetState::Request::PAUSED);

      auto result = set_state_service_->async_send_request(set_state_req);
      auto status = result.wait_for(std::chrono::milliseconds(1000));

      if (status == std::future_status::ready) {
        RCLCPP_DEBUG(rclcpp::get_logger("emergency_manager"), 
                     "Force pause state successfully set");
      } else if (status == std::future_status::timeout) {
        RCLCPP_ERROR(rclcpp::get_logger("emergency_manager"), 
                     "Timeout setting force pause state");
        return false;
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("emergency_manager"), 
                     "Failed to set force pause state");
        return false;
      }
    } else if (request->emergency_id == request->UNLOCK_FORCING) {
      // Desbloquea el forzamiento
      forced_emergency_ = false;
    } else {
      if (request->emergency_id > emergencies_.size()) {
        // El ID no se corresponde con una emergencia registrada
        return false;
      }
      // Modifica el estado de la emergencia
      switch (request->emergency_action) {
        case movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY:
          emergencies_[request->emergency_id - 1].state = true;
          break;

        case movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY:
          emergencies_[request->emergency_id - 1].state = false;
          break;
      }
    }

    // Determina el estado en el que debe estar el control
    // Ante la ausencia de emergencias, se coloca en RUNNING
    auto control_state = movbase2loc_msgs::srv::SetState::Request::RUNNING;
    if (!forced_emergency_) {
      for (const auto& emergency : emergencies_) {
        if (emergency.state) {
          switch (emergency.action) {
            case movbase2loc_msgs::srv::EmergencyManagement::Request::PAUSED:
              control_state = min(control_state, movbase2loc_msgs::srv::SetState::Request::PAUSED);
              break;
            case movbase2loc_msgs::srv::EmergencyManagement::Request::STOPED:
              control_state = movbase2loc_msgs::srv::SetState::Request::STOPED;
              break;
          }
        }
      }
    }

    auto set_state_req = std::make_shared<movbase2loc_msgs::srv::SetState::Request>();

    set_state_req->set__control_state(control_state);

    auto result = set_state_service_->async_send_request(set_state_req);
    auto status = result.wait_for(std::chrono::milliseconds(1000));

    if (status == std::future_status::ready) {
      RCLCPP_DEBUG(rclcpp::get_logger("emergency_manager"), 
                   "Control state successfully set to: %d", control_state);
    } else if (status == std::future_status::timeout) {
      RCLCPP_ERROR(rclcpp::get_logger("emergency_manager"), 
                   "Timeout setting control state to: %d", control_state);
      return false;
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("emergency_manager"), 
                   "Failed to set control state to: %d", control_state);
      return false;
    }

    return true;
  }


  void registerEmergency(const std::shared_ptr<movbase2loc_msgs::srv::EmergencyManagement_Request> request) {
    Emergency emergency = {request->emergency_action, false};
    emergencies_.push_back(emergency);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto node = std::make_shared<EmergencyManager>();

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
