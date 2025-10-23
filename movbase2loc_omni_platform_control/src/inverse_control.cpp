#include <signal.h>
#include <Eigen/Dense>
#include <chrono>
#include <memory>
#include <movbase2loc_msgs/msg/odometry.hpp>
#include <movbase2loc_msgs/msg/references.hpp>
#include <movbase2loc_msgs/msg/wheels.hpp>
#include <movbase2loc_msgs/srv/set_state.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std;
using namespace Eigen;

class InverseControl : public rclcpp::Node {
 public:
  InverseControl() : Node("inverse_control") {
    // Initialize subscribers
    odom_encoder_subscriber_ = this->create_subscription<movbase2loc_msgs::msg::Odometry>(
        "/odometry/encoder", 10, std::bind(&InverseControl::odomEncoderCallback, this, std::placeholders::_1));

    reference_trajectory_subscriber_ = this->create_subscription<movbase2loc_msgs::msg::References>(
        "/references/trajectory", 10,
        std::bind(&InverseControl::referenceTrajectoryCallback, this, std::placeholders::_1));

    // Initialize publishers
    torques_publisher_ = this->create_publisher<movbase2loc_msgs::msg::Wheels>("/references/torques", 10);

    state_svc_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    // Initialize service
    set_state_service_ = this->create_service<movbase2loc_msgs::srv::SetState>(
        "/setStateService",
        std::bind(&InverseControl::setStateCallback, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, state_svc_cb_group_);

    control_state_ = movbase2loc_msgs::srv::SetState::Request::STOPED;
    odometry_shadow_.time = rclcpp::Clock().now().seconds();
    odometry_shadow_.beta = 0;
    odometry_shadow_.d_beta = 0;
    odometry_shadow_.position.x = 0;
    odometry_shadow_.velocity.x = 0;
    odometry_shadow_.position.y = 0;
    odometry_shadow_.velocity.y = 0;
    odometry_shadow_.position.theta = 0;
    odometry_shadow_.velocity.theta = 0;

    reference_trajectory_shadow_.reading = false;
    reference_trajectory_shadow_.position.x = 0;
    reference_trajectory_shadow_.position.y = 0;
    reference_trajectory_shadow_.position.theta = 0;
    reference_trajectory_shadow_.velocity.x = 0;
    reference_trajectory_shadow_.velocity.y = 0;
    reference_trajectory_shadow_.velocity.theta = 0;
    reference_trajectory_shadow_.acceleration.x = 0;
    reference_trajectory_shadow_.acceleration.y = 0;
    reference_trajectory_shadow_.acceleration.theta = 0;

    this->declare_parameter("Inertial.Mb", 0.0);
    this->declare_parameter("Inertial.Ib", 0.0);
    this->declare_parameter("Inertial.Ir", 0.0);
    this->declare_parameter("Dimensions.L", 0.0);
    this->declare_parameter("Dimensions.R", 0.0);
    this->declare_parameter("Control.Kp", 0.0);
    this->declare_parameter("Control.Kd", 0.0);

    Mb = this->get_parameter("Inertial.Mb").as_double();
    Ib = this->get_parameter("Inertial.Ib").as_double();
    Ir = this->get_parameter("Inertial.Ir").as_double();
    L = this->get_parameter("Dimensions.L").as_double();
    R = this->get_parameter("Dimensions.R").as_double();
    Kp = this->get_parameter("Control.Kp").as_double();
    Kd = this->get_parameter("Control.Kd").as_double();

    timer_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    control_loop_timer_ =
        this->create_wall_timer(100ms, std::bind(&InverseControl::controlLoop, this), timer_cb_group_);
  }

 private:
  rclcpp::Subscription<movbase2loc_msgs::msg::Odometry>::SharedPtr odom_encoder_subscriber_;
  rclcpp::Subscription<movbase2loc_msgs::msg::References>::SharedPtr reference_trajectory_subscriber_;
  rclcpp::Publisher<movbase2loc_msgs::msg::Wheels>::SharedPtr torques_publisher_;
  rclcpp::Service<movbase2loc_msgs::srv::SetState>::SharedPtr set_state_service_;
  rclcpp::TimerBase::SharedPtr control_loop_timer_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
  rclcpp::CallbackGroup::SharedPtr state_svc_cb_group_;

  double Mb;  ///< Masa de la plataforma
  double Ib;  ///< Inercia de la plataforma
  double Ir;  ///< Inercia de las ruedas fijas
  double L;   ///< Dimensión L1 de la plataforma
  double R;   ///< Dimensión L2 de la plataforma
  double Kp;  ///< Constante proporcional del control inverso
  double Kd;  ///< Constante diferencial del control inverso

  uint8_t control_state_;
  movbase2loc_msgs::msg::References reference_trajectory_;         ///< Trayectoria de referencia. Sólo debe ser
                                                                   ///< usada dentro del lazo de control.
  movbase2loc_msgs::msg::References reference_trajectory_shadow_;  ///< Trayectoria de referencia 'sombra',
                                                                   ///< empleada para sincronizar la
                                                                   ///< actualización de la referencia con el
                                                                   ///< control
  movbase2loc_msgs::msg::Odometry odometry_;         ///< Odometría. Sólo debe ser usada dentro del lazo de
                                                     ///< control.
  movbase2loc_msgs::msg::Odometry odometry_shadow_;  ///< Odometría 'sombra', empleada para sincronizar la
                                                     ///< actualización de la referencia con el control

  void odomEncoderCallback(const movbase2loc_msgs::msg::Odometry::SharedPtr msg) { odometry_shadow_ = *msg; }

  void referenceTrajectoryCallback(const movbase2loc_msgs::msg::References::SharedPtr msg) {
    if (msg->reading) {
      reference_trajectory_shadow_ = *msg;
    } else {
      // Se asegura de que al final de la trayectoria las derivadas de q se
      // encuentren anuladas
      reference_trajectory_shadow_.velocity.x = 0;
      reference_trajectory_shadow_.velocity.y = 0;
      reference_trajectory_shadow_.velocity.theta = 0;
      reference_trajectory_shadow_.acceleration.x = 0;
      reference_trajectory_shadow_.acceleration.y = 0;
      reference_trajectory_shadow_.acceleration.theta = 0;
    }
  }

  bool setStateCallback(const std::shared_ptr<movbase2loc_msgs::srv::SetState::Request> request,
                        std::shared_ptr<movbase2loc_msgs::srv::SetState::Response> response) {
    if (request->control_state == request->QUERY) {
      response->set__control_state(control_state_);

      RCLCPP_DEBUG(rclcpp::get_logger("rclcpp"), "Current control state %u", control_state_);
      return true;
    }

    if ((request->control_state == request->PAUSED) || (request->control_state == request->RUNNING) ||
        (request->control_state == request->STOPED)) {
      // Sets new state
      control_state_ = request->control_state;

      // Reponds new state
      response->set__control_state(request->control_state);

      RCLCPP_DEBUG(rclcpp::get_logger("rclcpp"), "New state %u", request->control_state);
      return true;
    }

    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Unkown response, failing");
    return false;
  }

  void controlLoop() {
    if (control_state_ == movbase2loc_msgs::srv::SetState::Request::STOPED) {
      // Control detenido. Referencias de torque nulas.
      updateTorques(0, 0, 0);
    } else {
      if (control_state_ == movbase2loc_msgs::srv::SetState::Request::RUNNING) {
        // Control funcionando. Actualiza las variables.
        odometry_ = odometry_shadow_;
        reference_trajectory_ = reference_trajectory_shadow_;
      } else if (control_state_ == movbase2loc_msgs::srv::SetState::Request::PAUSED) {
        // Control pausado. Mantiene el valor de la última referencia, anulando sus velocidades y aceleraciones.
        odometry_ = odometry_shadow_;
        reference_trajectory_.velocity.x = 0;
        reference_trajectory_.velocity.y = 0;
        reference_trajectory_.velocity.theta = 0;
        reference_trajectory_.acceleration.x = 0;
        reference_trajectory_.acceleration.y = 0;
        reference_trajectory_.acceleration.theta = 0;
      }

      // Cálculo de los torques.
      // Ver la obtención de las ecuaciones en el Proyecto Final Cinto - Seguezzo

      // Matrices A y n
      MatrixXd d_q(3, 1);
      d_q << odometry_.velocity.x, odometry_.velocity.y, odometry_.velocity.theta;
      double d_theta = d_q(2);

      MatrixXd E(3, 3);
      E << -1 / (2 * R), sqrt(3) / (2 * R), -L / R, -1 / (2 * R), -sqrt(3) / (2 * R), -L / R, 1 / R, 0, -L / R;

      MatrixXd H(3, 3);
      H << Mb + 3 * Ir / (2 * pow(R, 2)), 0, 0, 0, Mb + 3 * Ir / (2 * pow(R, 2)), 0, 0, 0,
          Ib + 3 * Ir * pow(L, 2) / pow(R, 2);

      MatrixXd F(3, 3);
      F << 0, -Mb * d_theta, 0, Mb * d_theta, 0, 0, 0, 0, 0;

      MatrixXd A = E.transpose().inverse() * H;
      MatrixXd n = E.transpose().inverse() * F * d_q;

      // Señales de error
      MatrixXd ddq_ref(3, 1);
      ddq_ref << reference_trajectory_.acceleration.x, reference_trajectory_.acceleration.y,
          reference_trajectory_.acceleration.theta;

      MatrixXd dq_err(3, 1);
      dq_err << reference_trajectory_.velocity.x - odometry_.velocity.x,
          reference_trajectory_.velocity.y - odometry_.velocity.y,
          reference_trajectory_.velocity.theta - odometry_.velocity.theta;

      MatrixXd q_err(3, 1);
      q_err << reference_trajectory_.position.x - odometry_.position.x,
          reference_trajectory_.position.y - odometry_.position.y,
          reference_trajectory_.position.theta - odometry_.position.theta;

      MatrixXd y = ddq_ref + Kd * dq_err + Kp * q_err;

      // Torques
      MatrixXd tao(3, 1);
      tao = A * y + n;

      // Publica las referencias
      updateTorques(tao(0), tao(1), tao(2));
    }
  }

  void updateTorques(double left, double right, double front) {
    movbase2loc_msgs::msg::Wheels msg_out;

    msg_out.left = left;
    msg_out.right = right;
    msg_out.front = front;

    torques_publisher_->publish(msg_out);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto node = std::make_shared<InverseControl>();

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}