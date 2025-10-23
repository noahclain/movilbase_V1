#include <fstream>
#include <movbase2loc_msgs/msg/references.hpp>
#include <movbase2loc_msgs/srv/emergency_management.hpp>
#include <movbase2loc_msgs/srv/set_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>

using namespace std::chrono_literals;

class ReferenceTrajectory : public rclcpp::Node {
 public:
  ReferenceTrajectory() : Node("reference_trajectory") {
    // Publicador en "/references/trajectory"
    publisher_reference_trajectory_ =
        this->create_publisher<movbase2loc_msgs::msg::References>("/references/trajectory", 100);

    // Cliente del servicio de emergencia
    service_emergency_management_ =
        this->create_client<movbase2loc_msgs::srv::EmergencyManagement>("/emergencyManagementService");

    // Cliente del servicio de reset de la odometría

    odom_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_reset_odometry_ = this->create_client<std_srvs::srv::Trigger>(
        "/resetOdometryService", rmw_qos_profile_services_default, odom_cb_group);

    // Cliente del servicio de consulta de estado
    set_state_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_state_query_ = this->create_client<movbase2loc_msgs::srv::SetState>(
        "/setStateService", rmw_qos_profile_services_default, set_state_cb_group_);

    if (!service_state_query_->wait_for_service()) {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "set state service not available.");
      return;
    }

    // Servidor del servicio para iniciar una nueva trayectoria
    service_new_trajectory_ = this->create_service<std_srvs::srv::Trigger>(
        "/newTrajectoryService", std::bind(&ReferenceTrajectory::newTrajectoryCallback, this, std::placeholders::_2));

    // Servidor del servicio para detener la trayectoria
    service_stop_trajectory_ = this->create_service<std_srvs::srv::Trigger>(
        "/stopTrajectoryService", std::bind(&ReferenceTrajectory::stopTrajectoryCallback, this, std::placeholders::_2));

    // Inicialización
    reading_ = false;
    new_trajectory_flag_ = false;
    just_started_trajectory_ = false;

    this->declare_parameter("Trajectory.step_time", 0.0);
    this->declare_parameter("Trajectory.file", "");

    step_time_ = this->get_parameter("Trajectory.step_time").as_double();

    update_reference_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ =
        this->create_wall_timer(std::chrono::duration<double>(step_time_),
                                std::bind(&ReferenceTrajectory::updateReference, this), update_reference_cb_group_);
    // Registra la emergencia en el Emergency Manager con la acción de detener el control
    auto request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

    request->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::STOPED);
    request->set__emergency_id(movbase2loc_msgs::srv::EmergencyManagement::Request::REGISTER);

    auto result = service_emergency_management_->async_send_request(request);

    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      emergency_ID_ = result.get()->emergency_id;
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Register emergency id: %d", emergency_ID_);
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to register the emergency");
      rclcpp::shutdown();
    }

    // Inicia con la plataforma bloqueada en el estado de detención
    request = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

    request->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);
    request->set__emergency_id(emergency_ID_);

    service_emergency_management_->async_send_request(request);
  }

 private:
  rclcpp::CallbackGroup::SharedPtr odom_cb_group;
  rclcpp::CallbackGroup::SharedPtr set_state_cb_group_;
  rclcpp::CallbackGroup::SharedPtr update_reference_cb_group_;
  rclcpp::Publisher<movbase2loc_msgs::msg::References>::SharedPtr publisher_reference_trajectory_;
  rclcpp::Client<movbase2loc_msgs::srv::EmergencyManagement>::SharedPtr service_emergency_management_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr service_reset_odometry_;
  rclcpp::Client<movbase2loc_msgs::srv::SetState>::SharedPtr service_state_query_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_new_trajectory_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_stop_trajectory_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool reading_;
  bool new_trajectory_flag_;
  bool just_started_trajectory_;

  double step_time_;
  uint8_t emergency_ID_;
  std::ifstream trajectory_file_;

  bool newTrajectoryCallback(const std::shared_ptr<std_srvs::srv::Trigger_Response> response) {
    if (!reading_) {
      new_trajectory_flag_ = true;
      response->message = "Iniciando trayectoria...";
      response->success = true;
    } else {
      response->message =
          "La plataforma ya se encuentra ejecutando \
            una trayectoria. Detenga su ejecucion antes de comenzar una nueva";
      response->success = false;
    }

    return true;
  }

  bool stopTrajectoryCallback(const std::shared_ptr<std_srvs::srv::Trigger_Response> response) {
    if (!reading_) {
      response->message = "La plataforma no se encuentra ejecutando una trayectoria";
      response->success = false;
      return true;
    }

    response->message = "Deteniendo la lectura de la trayectoria...";
    reading_ = false;

    // Cierra el archivo
    trajectory_file_.close();

    movbase2loc_msgs::msg::References msg;
    msg.set__reading(false);

    // Envía una referencia con el mensaje de que se detuvo la lectura
    publisher_reference_trajectory_->publish(msg);

    // Bloquea a la plataforma en el estado de detención
    auto emergency_req = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

    emergency_req->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);
    emergency_req->set__emergency_id(emergency_ID_);

    auto result = service_emergency_management_->async_send_request(emergency_req);

    response->success = true;

    return true;
  }

  void updateReference() {
    if (new_trajectory_flag_) {
      step_time_ = this->get_parameter("Trajectory.step_time").as_double();
      timer_->cancel();
      timer_ = this->create_wall_timer(std::chrono::duration<double>(step_time_),
                                       std::bind(&ReferenceTrajectory::updateReference, this));

      // Abre el archivo
      new_trajectory_flag_ = false;
      std::string path_to_file;

      path_to_file = this->get_parameter("Trajectory.file").as_string();

      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Path to open: %s", path_to_file.c_str());

      trajectory_file_.open(path_to_file);

      if (!trajectory_file_) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to open the file");
      } else {
        // Comienza la lectura
        std::string dummyLine;
        getline(trajectory_file_, dummyLine);
        reading_ = true;

        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Initializing trayectory");
      }

      // Resetea la odometría
      auto reset_req = std::make_shared<std_srvs::srv::Trigger::Request>();

      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Resetting the odometry");
      auto odometry_result = service_reset_odometry_->async_send_request(reset_req);

      auto status = odometry_result.wait_for(100ms);
      while (status != std::future_status::ready) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "odometry service not available, waiting again...");
        status = odometry_result.wait_for(100ms);
      }

      // Desbloquea la plataforma
      auto emergency_req = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

      emergency_req->set__emergency_id(emergency_ID_);
      emergency_req->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::CLEAR_EMERGENCY);


      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Unblocking the platform");
      auto service_result = service_emergency_management_->async_send_request(emergency_req);

      auto emergency_status = service_result.wait_for(100ms);

      while (emergency_status != std::future_status::ready) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "emergency service not available, waiting again...");
        emergency_status = service_result.wait_for(100ms);
      }

      // Optimistic retry: Confirm state is RUNNING after clearing emergency
      const int max_retry_attempts = 5;
      bool state_confirmed = false;
      
      for (int retry_count = 0; retry_count < max_retry_attempts && !state_confirmed; ++retry_count) {
        auto state_msg = std::make_shared<movbase2loc_msgs::srv::SetState::Request>();
        state_msg->set__control_state(movbase2loc_msgs::srv::SetState::Request::QUERY);

        auto state_result = service_state_query_->async_send_request(state_msg);
        auto state_status = state_result.wait_for(100ms);
        
        while (state_status != std::future_status::ready) {
          RCLCPP_DEBUG(rclcpp::get_logger("rclcpp"), "state service not available, waiting...");
          state_status = state_result.wait_for(100ms);
        }

        auto control_state = state_result.get()->control_state;
        
        if (control_state == movbase2loc_msgs::srv::SetState::Request::RUNNING) {
          state_confirmed = true;
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "State confirmed as RUNNING after %d attempts", retry_count + 1);
        } else {
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "State not yet RUNNING (attempt %d/%d), retrying...", retry_count + 1, max_retry_attempts);
          rclcpp::sleep_for(std::chrono::milliseconds(10));
        }
      }
      
      if (state_confirmed) {
        just_started_trajectory_ = true;
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to confirm RUNNING state after %d attempts", max_retry_attempts);
        // Re-activate emergency since we couldn't confirm the state
        auto emergency_req = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();
        emergency_req->set__emergency_id(emergency_ID_);
        emergency_req->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);
        service_emergency_management_->async_send_request(emergency_req);
        reading_ = false;  // Don't start reading
        trajectory_file_.close();
        return;  // Exit early
      }
    }

    if (reading_) {
      auto control_state = movbase2loc_msgs::srv::SetState::Request::RUNNING;
      if(!just_started_trajectory_){
        RCLCPP_DEBUG(rclcpp::get_logger("rclcpp"), "Start to read the state");

        auto state_msg = std::make_shared<movbase2loc_msgs::srv::SetState::Request>();
        state_msg->set__control_state(movbase2loc_msgs::srv::SetState::Request::QUERY);

        auto result = service_state_query_->async_send_request(state_msg);

        auto status = result.wait_for(100ms);
        while (status != std::future_status::ready) {
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
          status = result.wait_for(100ms);
        }

        control_state = result.get()->control_state;
      }      
      just_started_trajectory_ = false;

      switch (control_state) {
        case movbase2loc_msgs::srv::SetState::Request::RUNNING:
          /* El archivo .txt debe estar ordenado como sigue: t x y theta dx dy dtheta ddx ddy ddtheta */

          float t, x, y, theta, dx, dy, dtheta, ddx, ddy, ddtheta;

          if (trajectory_file_ >> t >> x >> y >> theta >> dx >> dy >> dtheta >> ddx >> ddy >> ddtheta) {
            movbase2loc_msgs::msg::References msg;
            msg.reading = true;
            msg.position.x = x;
            msg.position.y = y;
            msg.position.theta = theta;
            msg.velocity.x = dx;
            msg.velocity.y = dy;
            msg.velocity.theta = dtheta;
            msg.acceleration.x = ddx;
            msg.acceleration.y = ddy;
            msg.acceleration.theta = ddtheta;

            publisher_reference_trajectory_->publish(msg);
          } else {
            // Fin del archivo
            reading_ = false;

            // Cierra el archivo
            trajectory_file_.close();

            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Reached EOF");

            // Envía una referencia con el mensaje de que se detuvo la lectura
            movbase2loc_msgs::msg::References msg;
            msg.reading = false;

            publisher_reference_trajectory_->publish(msg);

            // Espera 1 segundo
            rclcpp::sleep_for(std::chrono::seconds(1));

            // Bloquea a la plataforma en el estado de detención
            auto emergency_msg = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

            emergency_msg->set__emergency_id(emergency_ID_);
            emergency_msg->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);

            service_emergency_management_->async_send_request(emergency_msg);
          }

          break;

        case movbase2loc_msgs::srv::SetState::Request::PAUSED:
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Control is paused");
          // Just wait
          break;

        case movbase2loc_msgs::srv::SetState::Request::STOPED:
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Control has stoped");
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Stopping trajectory...");

          // Cierra el archivo
          reading_ = false;
          trajectory_file_.close();

          // Envía una referencia con el mensaje de que se detuvo la lectura
          auto msg = movbase2loc_msgs::msg::References();
          msg.reading = false;

          publisher_reference_trajectory_->publish(msg);

          // Bloquea a la plataforma en el estado de detención
          auto emergency_msg = std::make_shared<movbase2loc_msgs::srv::EmergencyManagement::Request>();

          emergency_msg->set__emergency_id(emergency_ID_);
          emergency_msg->set__emergency_action(movbase2loc_msgs::srv::EmergencyManagement::Request::SET_EMERGENCY);

          service_emergency_management_->async_send_request(emergency_msg);

          break;
      }
    }
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto node = std::make_shared<ReferenceTrajectory>();

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
