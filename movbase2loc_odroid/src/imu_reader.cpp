#include <wiringPi.h>
#include <wiringPiI2C.h>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/rclcpp.hpp>
#include "sensor_msgs/msg/imu.hpp"
#include <chrono>
#include <cstdlib>
#include <cmath>

// Macros
#define PIN_OUTPUT_ENABLE_ 6  ///< Pin de habilitación del buffer

#define SAMPLE_TIME 1  ///< Tiempo de muestreo del IMU

#define I2C_DEVICE "/dev/i2c-1"  ///< Dispositivo I2C

#define MPU6500_ADDRESS 0x68  ///< Dirección del MPU6500
/* Registros del MPU6500 */
#define PWR_MGMT_1 0x6B
#define SMPLRT_DIV 0x19
#define CONFIG 0x1A
#define GYRO_CONFIG 0x1B
#define ACCEL_CONFIG 0x1C
#define ACCEL_CONFIG_2 0x1D
#define INT_ENABLE 0x38
#define ACCEL_XOUT_H 0x3B
#define ACCEL_YOUT_H 0x3D
#define ACCEL_ZOUT_H 0x3F
#define GYRO_XOUT_H 0x43
#define GYRO_YOUT_H 0x45
#define GYRO_ZOUT_H 0x47
#define WHO_AM_I 0x75

#define WHO_AM_I_ID 0x70

using namespace std;

class ImuReader : public rclcpp::Node {
 public:
  ImuReader() : Node("imu_reader"), fd_(-1) {
    publisher_imu_reader_ = this->create_publisher<sensor_msgs::msg::Imu>("/sensors/imuRaw", 100);
    read_imu_controller_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&ImuReader::readImu, this));
  }

  void MPU6500_Init() {
    fd_ = wiringPiI2CSetupInterface(I2C_DEVICE, MPU6500_ADDRESS);
    
    if (fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "Unable to open I2C device: %s", I2C_DEVICE);
      RCLCPP_ERROR(this->get_logger(), "Make sure I2C is enabled and the device exists");
      RCLCPP_ERROR(this->get_logger(), "Try: sudo modprobe i2c-dev or check /boot/config.txt for dtparam=i2c_arm=on");
      rclcpp::shutdown();
      return;
    }

    int who_am_i = wiringPiI2CReadReg8(fd_, WHO_AM_I);
    if (who_am_i < 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to read WHO_AM_I register");
      rclcpp::shutdown();
      return;
    }
    
    if (who_am_i != WHO_AM_I_ID) {
      RCLCPP_ERROR(this->get_logger(), "I cannot find the device. Expected: 0x%02X, Got: 0x%02X", WHO_AM_I_ID, who_am_i);
      rclcpp::shutdown();
      return;
    }

    wiringPiI2CWriteReg8(fd_, PWR_MGMT_1,
                         (1 << 7)); /* Reset device, this resets all internal registers to their default values */

    rclcpp::sleep_for(std::chrono::milliseconds(100));

    while (wiringPiI2CReadReg8(fd_, PWR_MGMT_1) & (1 << 7)) {
      // Wait for the bit to clear
    };

    rclcpp::sleep_for(std::chrono::milliseconds(100));

    wiringPiI2CWriteReg8(
        fd_, PWR_MGMT_1,
        (1 << 3) | (1 << 0));  // Disable sleep mode, disable temperature sensor and use PLL as clock reference

    wiringPiI2CWriteReg8(fd_, SMPLRT_DIV, 0x0);       // Set the sample rate to 1kHz - 1kHz/(1+0) = 1kHz
    wiringPiI2CWriteReg8(fd_, CONFIG, 0x03);          // Disable FSYNC and set 41 Hz Gyro filtering, 1 KHz sampling
    wiringPiI2CWriteReg8(fd_, GYRO_CONFIG, 0x18);     // Set Gyro Full Scale Range to +-2000deg/s
    wiringPiI2CWriteReg8(fd_, ACCEL_CONFIG, 0x10);    // Set Accelerometer Full Scale Range to +-8g
    wiringPiI2CWriteReg8(fd_, ACCEL_CONFIG_2, 0x03);  // 41 Hz Acc filtering

    wiringPiI2CWriteReg8(fd_, INT_ENABLE, 0x0);  // Disable interrupt
  }

 private:
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_imu_reader_;
  rclcpp::TimerBase::SharedPtr read_imu_controller_;
  int fd_;

  void readImu() {
    if (fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "I2C not initialized");
      return;
    }

    sensor_msgs::msg::Imu msg_out;

    // Set timestamp
    msg_out.header.stamp = this->get_clock()->now();
    msg_out.header.frame_id = "imu_link";

    int16_t accel_x_raw = (int16_t)wiringPiI2CReadReg16(fd_, ACCEL_XOUT_H);
    int16_t accel_y_raw = (int16_t)wiringPiI2CReadReg16(fd_, ACCEL_YOUT_H);
    int16_t accel_z_raw = (int16_t)wiringPiI2CReadReg16(fd_, ACCEL_ZOUT_H);

    int16_t gyro_x_raw = (int16_t)wiringPiI2CReadReg16(fd_, GYRO_XOUT_H);
    int16_t gyro_y_raw = (int16_t)wiringPiI2CReadReg16(fd_, GYRO_YOUT_H);
    int16_t gyro_z_raw = (int16_t)wiringPiI2CReadReg16(fd_, GYRO_ZOUT_H);

    const double accel_scale = 9.80665 / 4096.0;  // g to m/s^2 conversion
    msg_out.linear_acceleration.x = accel_x_raw * accel_scale;
    msg_out.linear_acceleration.y = accel_y_raw * accel_scale;
    msg_out.linear_acceleration.z = accel_z_raw * accel_scale;

    const double gyro_scale = (M_PI / 180.0) / 16.4;  // degrees to radians conversion
    msg_out.angular_velocity.x = gyro_x_raw * gyro_scale;
    msg_out.angular_velocity.y = gyro_y_raw * gyro_scale;
    msg_out.angular_velocity.z = gyro_z_raw * gyro_scale;

    // Set covariance matrices (unknown covariance)
    for (int i = 0; i < 9; i++) {
      msg_out.linear_acceleration_covariance[i] = -1;
      msg_out.angular_velocity_covariance[i] = -1;
      msg_out.orientation_covariance[i] = -1;
    }

    publisher_imu_reader_->publish(msg_out);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ImuReader>();

  if (wiringPiSetup() == -1) {
    RCLCPP_ERROR(rclcpp::get_logger("imu_reader"), "Failed to initialize wiringPi");
    return EXIT_FAILURE;
  }

  pinMode(PIN_OUTPUT_ENABLE_, OUTPUT);

  digitalWrite(PIN_OUTPUT_ENABLE_, HIGH);

  node->MPU6500_Init();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return EXIT_SUCCESS;
}
