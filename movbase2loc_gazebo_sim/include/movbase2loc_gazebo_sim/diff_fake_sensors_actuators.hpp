/**
 * @file diff_fake_sensors_actuators.h
 * @brief Archivo de cabecera para el nodo "diff_fake_sensors_actuators"
 *
 * Define la clase utilizada por el nodo e incluye las librerías
 * y los archivos de cabecera necesarios.
 *
 * @author Cinto, Felipe
 * @author Seguezzo, Franco
 * @version 0.1
 * @date 2020-10-04
 *
 * @copyright Copyright (c) 2020
 *
 */
#ifndef DIFF_FAKE_SENSORS_ACTUATORS_H_
#define DIFF_FAKE_SENSORS_ACTUATORS_H_

#include "rclcpp/rclcpp.hpp"

// Mensajes
//
#include <std_msgs/msg/float64_multi_array.hpp>
#include "movbase2loc_msgs/msg/ultrasonic.hpp"
#include "movbase2loc_msgs/msg/wheels.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64.hpp"

// #include <sensor_msgs::msg/JointState.h>
// #include <plataforma_msgs/Wheels.h>
// #include <std_msgs/Float64.h>
// #include <sensor_msgs::msg/LaserScan.h>
// #include <plataforma_msgs/Ultrasonic.h>

/**
 * @brief Aloja las funciones del nodo "diff_fake_sensors_actuators"
 *
 */
namespace diff_fake_sensors_actuators {
/*------------------------------------------------------------------------------
 *  Clase para el nodo
 *------------------------------------------------------------------------------*/
/**
 * @brief Define la funcionalidad del nodo "diff_fake_sensors_actuators"
 *
 */
class DiffFakeSensorsActuators : public rclcpp::Node {
 public:
  /*------------------------------------------------------------------------------
   *  Prototipos de funciones
   *------------------------------------------------------------------------------*/

  /**
   * @brief Constructor de la clase
   *
   * @param [in] nodeHandle Handler del nodo
   */
  DiffFakeSensorsActuators(const std::string& node_name);

  /**
   * @brief Destructor de la clase
   *
   */
  virtual ~DiffFakeSensorsActuators();

 private:
  /*------------------------------------------------------------------------------
   *  ROS NodeHandle
   *------------------------------------------------------------------------------*/
  rclcpp::Node::SharedPtr nodeHandle_;  ///< Handler del nodo

  /*------------------------------------------------------------------------------
   *  ROS Publicadores
   *------------------------------------------------------------------------------*/
  rclcpp::Publisher<movbase2loc_msgs::msg::Wheels>::SharedPtr publisher_encoders_;   ///< Encoders
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_torque_;  ///< Referencia de torque
  rclcpp::Publisher<movbase2loc_msgs::msg::Ultrasonic>::SharedPtr
      publisher_ultrasonics_;  ///< Distancias mìnimas de los ultrasonidos

  /*------------------------------------------------------------------------------
   *  ROS Suscriptores
   *------------------------------------------------------------------------------*/
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriber_joint_states_;  ///< Joint states
  rclcpp::Subscription<movbase2loc_msgs::msg::Wheels>::SharedPtr subscriber_torques_;      ///< Referencias de torques
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      subscriber_ultrasonic_back_;  ///< Sensor ultrasonido trasero
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      subscriber_ultrasonic_left_;  ///< Sensor ultrasonido izquierdo
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      subscriber_ultrasonic_right_;  ///< Sensor ultrasonido derecho

  /*------------------------------------------------------------------------------
   *  Variables
   *------------------------------------------------------------------------------*/
  movbase2loc_msgs::msg::Ultrasonic ultrasonics_msg_;  ///< Valores mínimos de los ultrasonidos

  /*------------------------------------------------------------------------------
   *  Prototipos de funciones
   *------------------------------------------------------------------------------*/

  /**
   * @brief Callback para el suscriptor "subscriber_joint_states_"
   *
   * @param [in] msg Mensaje recibido
   */
  void jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Callback para el suscriptor "subscriber_torques_"
   *
   * @param [in] msg Mensaje recibido
   */
  void torquesCallback(const std::shared_ptr<movbase2loc_msgs::msg::Wheels> msg);
  // void torquesCallback(const movbase2loc_msgs::WheelsConstPtr &msg);

  /**
   * @brief Callback para el suscriptor "subscriber_ultrasonic_back_"
   *
   * @param [in] msg Mensaje recibido
   */
  void ultrasonicBackCallback(const std::shared_ptr<sensor_msgs::msg::LaserScan> msg);
  // void ultrasonicBackCallback(const sensor_msgs::msg::LaserScanConstPtr &msg);

  /**
   * @brief Callback para el suscriptor "subscriber_ultrasonic_left_"
   *
   * @param [in] msg Mensaje recibido
   */
  void ultrasonicLeftCallback(const std::shared_ptr<sensor_msgs::msg::LaserScan> msg);
  // void ultrasonicLeftCallback(const sensor_msgs::msg::LaserScanConstPtr &msg);

  /**
   * @brief Callback para el suscriptor "subscriber_ultrasonic_right_"
   *
   * @param [in] msg Mensaje recibido
   */
  void ultrasonicRightCallback(const std::shared_ptr<sensor_msgs::msg::LaserScan> msg);
};

}  // namespace diff_fake_sensors_actuators

#endif  // DIFF_FAKE_SENSORS_ACTUATORS_H_
