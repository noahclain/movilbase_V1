
/**
 * @file odom_encoder_generator.cpp
 * @brief Código fuente para el nodo "odom_encoder_generator"
 *
 * Este nodo genera la odometría a partir de la información proveniente de los encoders.
 *
 * @author Cinto, Felipe
 * @author Seguezzo, Franco
 * @version 0.1
 * @date 2020-10-04
 *
 * @copyright Copyright (c) 2020
 *
 */

#include <signal.h>
#include <Eigen/Dense>
#include <chrono>
#include <memory>
#include <movbase2loc_msgs/msg/odometry.hpp>
#include <movbase2loc_msgs/msg/wheels.hpp>
#include <movbase2loc_msgs/srv/set_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace Eigen;
using namespace std;

class OdomEncoderGenerator : public rclcpp::Node {
 public:
  OdomEncoderGenerator() : Node("odom_encoder_generator") {
    subscriber_encoders_ = this->create_subscription<movbase2loc_msgs::msg::Wheels>(
        "/sensors/encoders", 100, std::bind(&OdomEncoderGenerator::encoderCallback, this, std::placeholders::_1));

    publisher_q_odometry_ = this->create_publisher<movbase2loc_msgs::msg::Odometry>("/odometry/encoder", 100);
    publisher_xi_odometry_ = this->create_publisher<movbase2loc_msgs::msg::Odometry>("/odometry/encoder/xi", 100);

    // Servicio de reset de la odometría
    service_resetOdometry_ = this->create_service<std_srvs::srv::Trigger>(
        "/resetOdometryService", std::bind(&OdomEncoderGenerator::resetOdometryCallback, this, std::placeholders::_2));

    // Inicialización de la odometría q
    odometry_q_prev_.time = rclcpp::Clock().now().seconds();
    odometry_q_prev_.beta = 0;
    odometry_q_prev_.d_beta = 0;
    odometry_q_prev_.position.x = 0;
    odometry_q_prev_.velocity.x = 0;
    odometry_q_prev_.position.y = 0;
    odometry_q_prev_.velocity.y = 0;
    odometry_q_prev_.position.theta = 0;
    odometry_q_prev_.velocity.theta = 0;

    // Inicialización de la odometría xi
    odometry_xi_prev_.time = rclcpp::Clock().now().seconds();
    odometry_xi_prev_.beta = 0;
    odometry_xi_prev_.d_beta = 0;
    odometry_xi_prev_.position.x = 0;
    odometry_xi_prev_.velocity.x = 0;
    odometry_xi_prev_.position.y = 0;
    odometry_xi_prev_.velocity.y = 0;
    odometry_xi_prev_.position.theta = 0;
    odometry_xi_prev_.velocity.theta = 0;

    this->declare_parameter("Lengths.L1", 0.0);
    this->declare_parameter("Lengths.L2", 0.0);
    this->declare_parameter("Lengths.a", 0.0);
    this->declare_parameter("Lengths.b", 0.0);
    this->declare_parameter("Lengths.d", 0.0);
    this->declare_parameter("Radius.Rf", 0.0);
    this->declare_parameter("Radius.Rc", 1.0);

    L1 = this->get_parameter("Lengths.L1").as_double();
    L2 = this->get_parameter("Lengths.L2").as_double();
    a = this->get_parameter("Lengths.a").as_double();
    b = this->get_parameter("Lengths.b").as_double();
    d = this->get_parameter("Lengths.d").as_double();
    Rf = this->get_parameter("Radius.Rf").as_double();
    Rc = this->get_parameter("Radius.Rc").as_double();

    // Parámetros de la cinemática inversa
    alpha_ = (a + b) / (L1 + L2);
    rho_ = Rf / Rc;
    gamma_ = 0.5 * (L1 - L2) / (L1 + L2);
    delta_ = Rf / d;
    lambda_ = d / (L1 + L2);
  }

  ~OdomEncoderGenerator() {}

 private:
  rclcpp::Subscription<movbase2loc_msgs::msg::Wheels>::SharedPtr subscriber_encoders_;

  rclcpp::Publisher<movbase2loc_msgs::msg::Odometry>::SharedPtr publisher_q_odometry_;
  rclcpp::Publisher<movbase2loc_msgs::msg::Odometry>::SharedPtr publisher_xi_odometry_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_resetOdometry_;
  movbase2loc_msgs::msg::Odometry odometry_q_prev_;
  movbase2loc_msgs::msg::Odometry odometry_xi_prev_;

  double L1;  ///< Dimensión L1 de la plataforma
  double L2;  ///< Dimensión L2 de la plataforma
  double a;   ///< Dimensión a de la plataforma
  double b;   ///< Dimensión b de la plataforma
  double d;   ///< Dimensión d de la plataforma
  double Rf;  ///< Radio de las ruedas fijas
  double Rc;  ///< Radio de la rueda caster

  double alpha_;
  double rho_;
  double gamma_;
  double delta_;
  double lambda_;

  /**
   * Calcula la velocidad de la plataforma a partir de la velocidad enviada
   * por los encoders aplicando un modelo cinemático inverso.
   * Obtiene la posición integrando las velocidades aplicando la regla del trapecio.
   */
  void encoderCallback(const movbase2loc_msgs::msg::Wheels& msg) {
    // Ver la obtención de las ecuaciones en el Proyecto Final Cinto - Seguezzo

    double cos_beta = cos(odometry_q_prev_.beta);
    double sin_beta = sin(odometry_q_prev_.beta);
    double theta = odometry_q_prev_.position.theta;

    /* ----------------------------------------------------------
     * Odometría en q
     * ----------------------------------------------------------*/
    double d_phi_r1 = msg.left;
    double d_phi_r2 = msg.right;
    double d_phi_rc = rho_ * (alpha_ * (d_phi_r2 - d_phi_r1) * sin_beta +
                              cos_beta * (gamma_ * (d_phi_r2 - d_phi_r1) + 0.5 * (d_phi_r1 + d_phi_r2)));

    MatrixXd d_phi(3, 1);
    d_phi << d_phi_r1, d_phi_r2, d_phi_rc;

    MatrixXd ESigma(3, 2);
    ESigma << 1 / Rf, -L1 / Rf, 1 / Rf, L2 / Rf, cos_beta / Rc, (a + b) * sin_beta / Rc;

    MatrixXd d_q = pinv(ESigma) * d_phi;

    double d_beta = delta_ * ((alpha_ * cos_beta - lambda_) * (d_phi_r2 - d_phi_r1) -
                              sin_beta * (gamma_ * (d_phi_r2 - d_phi_r1) + 0.5 * (d_phi_r1 + d_phi_r2)));

    // Integración a través de la regla del trapecio

    auto time = rclcpp::Clock().now();
    double delta_time = time.seconds() - odometry_q_prev_.time;

    odometry_q_prev_.beta = odometry_q_prev_.beta + (d_beta + odometry_q_prev_.d_beta) / 2 * delta_time;
    odometry_q_prev_.d_beta = d_beta;

    odometry_q_prev_.position.y = odometry_q_prev_.position.y + (d_q(0) + odometry_q_prev_.velocity.y) / 2 * delta_time;
    odometry_q_prev_.velocity.y = d_q(0);

    odometry_q_prev_.position.theta =
        odometry_q_prev_.position.theta + (d_q(1) + odometry_q_prev_.velocity.theta) / 2 * delta_time;
    odometry_q_prev_.velocity.theta = d_q(1);

    odometry_q_prev_.time = time.seconds();

    // Publica el mensaje
    publisher_q_odometry_->publish(odometry_q_prev_);

    /* ----------------------------------------------------------
     * Odometría en Xi
     * ----------------------------------------------------------*/
    MatrixXd RotTransSigma(3, 2);
    RotTransSigma << -sin(theta), -a * cos(theta), cos(theta), -a * sin(theta), 0, 1;

    MatrixXd d_Xi = RotTransSigma * d_q;

    odometry_xi_prev_.position.x =
        odometry_xi_prev_.position.x + (d_Xi(0) + odometry_xi_prev_.velocity.x) / 2 * delta_time;
    odometry_xi_prev_.velocity.x = d_Xi(0);

    odometry_xi_prev_.position.y =
        odometry_xi_prev_.position.y + (d_Xi(1) + odometry_xi_prev_.velocity.y) / 2 * delta_time;
    odometry_xi_prev_.velocity.y = d_Xi(1);

    odometry_xi_prev_.position.theta =
        odometry_xi_prev_.position.theta + (d_Xi(2) + odometry_xi_prev_.velocity.theta) / 2 * delta_time;
    odometry_xi_prev_.velocity.theta = d_Xi(2);

    odometry_xi_prev_.beta = odometry_q_prev_.beta;
    odometry_xi_prev_.d_beta = odometry_q_prev_.d_beta;

    odometry_xi_prev_.time = time.seconds();

    // Publica el mensaje
    publisher_xi_odometry_->publish(odometry_xi_prev_);
  }
  /**
   * Resetea únicamente la odometría en q, que es la utilizada en el control.
   */
  void resetOdometryCallback(const std::shared_ptr<std_srvs::srv::Trigger_Response> response) {
    odometry_q_prev_.time = rclcpp::Clock().now().seconds();
    odometry_q_prev_.beta = 0;
    odometry_q_prev_.d_beta = 0;
    odometry_q_prev_.position.x = 0;
    odometry_q_prev_.velocity.x = 0;
    odometry_q_prev_.position.y = 0;
    odometry_q_prev_.velocity.y = 0;
    odometry_q_prev_.position.theta = 0;
    odometry_q_prev_.velocity.theta = 0;

    response->success = true;
  }

  Eigen::MatrixXd pinv(Eigen::MatrixXd Matrix) { return (Matrix.transpose() * Matrix).inverse() * Matrix.transpose(); }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdomEncoderGenerator>();

  rclcpp::spin(node);

  return EXIT_SUCCESS;
}