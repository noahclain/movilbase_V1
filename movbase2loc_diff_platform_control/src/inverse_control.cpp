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

    this->declare_parameter("Lengths.L1", 0.0);
    this->declare_parameter("Lengths.L2", 0.0);
    this->declare_parameter("Lengths.a", 0.0);
    this->declare_parameter("Lengths.b", 0.0);
    this->declare_parameter("Radius.Rf", 0.0);
    this->declare_parameter("Radius.Rc", 1.0);
    this->declare_parameter("Inertial.Mb", 0.0);
    this->declare_parameter("Inertial.Ib", 0.0);
    this->declare_parameter("Inertial.IRf", 0.0);
    this->declare_parameter("Inertial.IRc", 0.0);
    this->declare_parameter("Control.Kp", 0.0);
    this->declare_parameter("Control.Kd", 0.0);

    L1 = this->get_parameter("Lengths.L1").as_double();
    L2 = this->get_parameter("Lengths.L2").as_double();
    a = this->get_parameter("Lengths.a").as_double();
    b = this->get_parameter("Lengths.b").as_double();
    Rf = this->get_parameter("Radius.Rf").as_double();
    Rc = this->get_parameter("Radius.Rc").as_double();
    Mb = this->get_parameter("Inertial.Mb").as_double();
    Ib = this->get_parameter("Inertial.Ib").as_double();
    IRf = this->get_parameter("Inertial.IRf").as_double();
    IRc = this->get_parameter("Inertial.IRc").as_double();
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

  double Mb;   ///< Masa de la plataforma
  double Ib;   ///< Inercia de la plataforma
  double IRf;  ///< Inercia de las ruedas fijas
  double IRc;  ///< Inercia de la rueda caster
  double L1;   ///< Dimensión L1 de la plataforma
  double L2;   ///< Dimensión L2 de la plataforma
  double a;    ///< Dimensión a de la plataforma
  double b;    ///< Dimensión b de la plataforma
  double Rf;   ///< Radio de las ruedas fijas
  double Rc;   ///< Radio de la rueda caster
  double Kp;   ///< Constante proporcional del control inverso
  double Kd;   ///< Constante diferencial del control inverso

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
    if (control_state_ == movbase2loc_msgs::srv::SetState_Request::STOPED) {
      // Control detenido. Referencias de torque nulas.
      updateTorques(0, 0);
    } else {
      if (control_state_ == movbase2loc_msgs::srv::SetState_Request::RUNNING) {
        // Control funcionando. Actualiza las variables.
        odometry_ = odometry_shadow_;
        reference_trajectory_ = reference_trajectory_shadow_;
      } else if (control_state_ == movbase2loc_msgs::srv::SetState_Request::PAUSED) {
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
      MatrixXd d_q(2, 1);
      d_q << odometry_.velocity.y, odometry_.velocity.theta;
      double d_theta = d_q(1);
      double d_beta = odometry_.d_beta;
      double cos_beta = cos(odometry_.beta);
      double sin_beta = sin(odometry_.beta);
      double sin_2_beta = sin(2 * odometry_.beta);

      MatrixXd H(2, 2);
      H(0, 0) = Mb + 2 * IRf / pow(Rf, 2) + IRc * pow(cos_beta, 2) / pow(Rc, 2);
      H(0, 1) = IRf * (L2 - L1) / pow(Rf, 2) + IRc * (a + b) * sin_2_beta / (2 * pow(Rc, 2));
      H(1, 0) = H(0, 1);
      H(1, 1) =
          Ib + Mb * pow(a, 2) + IRc * pow((a + b) * sin_beta, 2) / pow(Rc, 2) + IRf * (L1 * L1 + L2 * L2) / pow(Rf, 2);

      MatrixXd F(2, 2);
      F(0, 0) = -IRc * sin_2_beta * d_beta / (2 * pow(Rc, 2));
      F(0, 1) = -a * Mb * d_theta + IRc * (a + b) * pow(cos_beta, 2) * d_beta / pow(Rc, 2);
      F(1, 0) = a * Mb * d_theta - IRc * (a + b) * pow(sin_beta, 2) * d_beta / pow(Rc, 2);
      F(1, 1) = IRc * pow((a + b), 2) * sin_2_beta * d_beta / (2 * pow(Rc, 2));

      MatrixXd BP(2, 2);
      BP << 1 / Rf, 1 / Rf, -L1 / Rf, L2 / Rf;

      MatrixXd A = BP.inverse() * H;
      MatrixXd n = BP.inverse() * F * d_q;

      // Señales de error
      MatrixXd ddq_ref(2, 1);
      ddq_ref << reference_trajectory_.acceleration.y, reference_trajectory_.acceleration.theta;

      MatrixXd q_err(2, 1);
      q_err << reference_trajectory_.position.y - odometry_.position.y,
          reference_trajectory_.position.theta - odometry_.position.theta;

      MatrixXd dq_err(2, 1);
      dq_err << reference_trajectory_.velocity.y - odometry_.velocity.y,
          reference_trajectory_.velocity.theta - odometry_.velocity.theta;

      MatrixXd y = ddq_ref + Kd * dq_err + Kp * q_err;

      // Torques
      MatrixXd tao(2, 1);
      tao = A * y + n;

      // Publica las referencias
      updateTorques(tao(0), tao(1));
    }
  }

  void updateTorques(double left, double right) {
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Publishing torque references to rigth: %f left: %f", left, right);
    movbase2loc_msgs::msg::Wheels msg_out;

    msg_out.left = left;
    msg_out.right = right;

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