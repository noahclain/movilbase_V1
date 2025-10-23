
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

    // Servicio de reset de la odometría
    service_resetOdometry_ = this->create_service<std_srvs::srv::Trigger>(
        "/resetOdometryService", std::bind(&OdomEncoderGenerator::resetOdometryCallback, this, std::placeholders::_2));

    // Inicialización de la odometría q
    odometry_q_prev_.time = rclcpp::Clock().now().seconds();
    odometry_q_prev_.position.x = 0;
    odometry_q_prev_.velocity.x = 0;
    odometry_q_prev_.position.y = 0;
    odometry_q_prev_.velocity.y = 0;
    odometry_q_prev_.position.theta = 0;
    odometry_q_prev_.velocity.theta = 0;

    this->declare_parameter("Dimensions.L", 0.0);
    this->declare_parameter("Dimensions.R", 0.0);

    L = this->get_parameter("Dimensions.L").as_double();
    R = this->get_parameter("Dimensions.R").as_double();
  }

  ~OdomEncoderGenerator() {}

 private:
  rclcpp::Subscription<movbase2loc_msgs::msg::Wheels>::SharedPtr subscriber_encoders_;

  rclcpp::Publisher<movbase2loc_msgs::msg::Odometry>::SharedPtr publisher_q_odometry_;
  rclcpp::Publisher<movbase2loc_msgs::msg::Odometry>::SharedPtr publisher_xi_odometry_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_resetOdometry_;
  movbase2loc_msgs::msg::Odometry odometry_q_prev_;
  movbase2loc_msgs::msg::Odometry odometry_xi_prev_;

  double L;  ///< Dimensión L1 de la plataforma
  double R;  ///< Dimensión L2 de la plataforma

  /**
   * Calcula la velocidad de la plataforma a partir de la velocidad enviada
   * por los encoders aplicando un modelo cinemático inverso.
   * Obtiene la posición integrando las velocidades aplicando la regla del trapecio.
   */
  void encoderCallback(const movbase2loc_msgs::msg::Wheels& msg) {
    MatrixXd d_phi(3, 1);
    d_phi << msg.left, msg.right, msg.front;

    MatrixXd E(3, 3);
    E << -1 / (2 * R), sqrt(3) / (2 * R), -L / R, -1 / (2 * R), -sqrt(3) / (2 * R), -L / R, 1 / R, 0, -L / R;

    MatrixXd d_q = E.inverse() * d_phi;

    // Integración a través de la regla del trapecio
    auto time = rclcpp::Clock().now();
    double delta_time = time.seconds() - odometry_q_prev_.time;

    odometry_q_prev_.position.x = odometry_q_prev_.position.x + (d_q(0) + odometry_q_prev_.velocity.x) / 2 * delta_time;
    odometry_q_prev_.velocity.x = d_q(0);

    odometry_q_prev_.position.y = odometry_q_prev_.position.y + (d_q(1) + odometry_q_prev_.velocity.y) / 2 * delta_time;
    odometry_q_prev_.velocity.y = d_q(1);

    odometry_q_prev_.position.theta =
        odometry_q_prev_.position.theta + (d_q(2) + odometry_q_prev_.velocity.theta) / 2 * delta_time;
    odometry_q_prev_.velocity.theta = d_q(2);

    odometry_q_prev_.time = time.seconds();

    // Publica el mensaje
    publisher_q_odometry_->publish(odometry_q_prev_);
  }
  /**
   * Resetea únicamente la odometría en q, que es la utilizada en el control.
   */
  void resetOdometryCallback(const std::shared_ptr<std_srvs::srv::Trigger_Response> response) {
    odometry_q_prev_.time = rclcpp::Clock().now().seconds();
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