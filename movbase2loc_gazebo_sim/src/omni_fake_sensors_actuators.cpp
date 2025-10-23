/**
 * @file omni_fake_sensors_actuators.cpp
 * @brief Código fuente para el nodo "omni_fake_sensors_actuators"
 *
 * Este nodo actúa como interfaz entre el modelo omnidireccional de Gazebo
 * y el nodo de control, simulando la acción de los sensores y actuadores.
 *
 * - Toma los valores de los joint states de gazebo correspondientes a las
 * ruedas del modelo  y los publica en un tópico destinado para tal fin.
 * Así, simula la publicación procedente de los encoders reales.
 *
 * - Además, recibe las referencias de torque provenientes del nodo de control y
 * las retransmite hacia los controladores en Gazebo.
 *
 * @author Cinto, Felipe
 * @author Seguezzo, Franco
 * @version 0.1
 * @date 2020-10-04
 *
 * @copyright Copyright (c) 2020
 *
 */
#include <movbase2loc_gazebo_sim/omni_fake_sensors_actuators.hpp>

namespace omni_fake_sensors_actuators {
/*------------------------------------------------------------------------------
 *  Definición de las funciones
 *------------------------------------------------------------------------------*/
/**
 * Inicializa los suscriptores y publicadores
 */

OmniFakeSensorsActuators::OmniFakeSensorsActuators(const std::string& node_name) : rclcpp::Node(node_name) {
  // Subscriptions
  subscriber_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, std::bind(&OmniFakeSensorsActuators::jointStatesCallback, this, std::placeholders::_1));

  subscriber_torques_ = this->create_subscription<movbase2loc_msgs::msg::Wheels>(
      "/references/torques", 10, std::bind(&OmniFakeSensorsActuators::torquesCallback, this, std::placeholders::_1));

  subscriber_ultrasonic_back_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/platform_omni/ultrasonic/back", 10,
      std::bind(&OmniFakeSensorsActuators::ultrasonicBackCallback, this, std::placeholders::_1));

  subscriber_ultrasonic_right_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/platform_omni/ultrasonic/right", 10,
      std::bind(&OmniFakeSensorsActuators::ultrasonicRightCallback, this, std::placeholders::_1));

  subscriber_ultrasonic_left_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/platform_omni/ultrasonic/left", 10,
      std::bind(&OmniFakeSensorsActuators::ultrasonicLeftCallback, this, std::placeholders::_1));

  // Publishers
  publisher_encoders_ = this->create_publisher<movbase2loc_msgs::msg::Wheels>("/sensors/encoders", 10);

  publisher_torque_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/effort_controller/commands", 10);

  publisher_ultrasonics_ = this->create_publisher<movbase2loc_msgs::msg::Ultrasonic>("/sensors/ultrasonics", 10);

  // Initialization
  ultrasonics_msg_.back = 0;
  ultrasonics_msg_.left = 0;
  ultrasonics_msg_.right = 0;
}

OmniFakeSensorsActuators::~OmniFakeSensorsActuators() {}

/**
 * Toma los valores de los joint states correspondientes a las ruedas
 * y los publica en el tópico "/sensors/encoders".
 */

void OmniFakeSensorsActuators::jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  movbase2loc_msgs::msg::Wheels msg_out;  // Mensaje de salida

  // Navega entre los joint states en busca de las ruedas
  for (std::size_t i = 0; i < msg->name.size(); i++) {
    if (msg->name[i] == "front_wheel_joint") {
      // Guarda los valores de la rueda frontal
      msg_out.front = msg->velocity[i];
    } else if (msg->name[i] == "right_wheel_joint") {
      // Guarda los valores de la rueda derecha
      msg_out.right = msg->velocity[i];
    } else if (msg->name[i] == "left_wheel_joint") {
      // Guarda los valores de la rueda izquierda
      msg_out.left = msg->velocity[i];
    }
  }

  // Publica el estado de las ruedas
  publisher_encoders_->publish(msg_out);
}

/**
 * Toma los valores del sensor de ultrasonido
 * trasero de Gazebo y publica el mínimo.
 */
void OmniFakeSensorsActuators::torquesCallback(const std::shared_ptr<movbase2loc_msgs::msg::Wheels> msg) {
  std_msgs::msg::Float64MultiArray commands;

  commands.data.push_back(msg->left);
  commands.data.push_back(msg->right);
  commands.data.push_back(msg->front);

  publisher_torque_->publish(commands);
}

/**
 * Toma los valores del sensor de ultrasonido
 * trasero de Gazebo y publica el mínimo.
 */
void OmniFakeSensorsActuators::ultrasonicBackCallback(const std::shared_ptr<sensor_msgs::msg::LaserScan> msg) {
  ultrasonics_msg_.back = *std::min_element(msg->ranges.begin(), msg->ranges.end());
  publisher_ultrasonics_->publish(ultrasonics_msg_);
}

/**
 * Toma los valores del sensor de ultrasonido
 * izquierdo de Gazebo y publica el mínimo.
 */
void OmniFakeSensorsActuators::ultrasonicLeftCallback(const std::shared_ptr<sensor_msgs::msg::LaserScan> msg) {
  ultrasonics_msg_.left = *std::min_element(msg->ranges.begin(), msg->ranges.end());
  publisher_ultrasonics_->publish(ultrasonics_msg_);
}

/**
 * Toma los valores del sensor de ultrasonido
 * derecho de Gazebo y publica el mínimo.
 */
void OmniFakeSensorsActuators::ultrasonicRightCallback(const std::shared_ptr<sensor_msgs::msg::LaserScan> msg) {
  ultrasonics_msg_.right = *std::min_element(msg->ranges.begin(), msg->ranges.end());
  publisher_ultrasonics_->publish(ultrasonics_msg_);
}

}  // namespace omni_fake_sensors_actuators

/*------------------------------------------------------------------------------
 *  Main
 *------------------------------------------------------------------------------*/
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<omni_fake_sensors_actuators::OmniFakeSensorsActuators>("omniFakeSensorsActuators");

  rclcpp::spin(node);

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
