cmake_minimum_required(VERSION 3.8)
project(movbase2loc_odroid)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_compile_options(-l wiringPi)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(movbase2loc_msgs REQUIRED)
find_package(std_srvs REQUIRED)

find_library(WIRINGPI_LIBRARY wiringPi REQUIRED)
find_path(WIRINGPI_INCLUDEDIR wiringPi.h 
    PATHS 
    /usr/include/wiringpi2
    /usr/include 
    /usr/local/include 
    /opt/local/include
    REQUIRED)

if(NOT WIRINGPI_LIBRARY)
  message(FATAL_ERROR "WiringPi not found. Please install WiringPi.")
endif()

add_executable(imu_reader src/imu_reader.cpp)
ament_target_dependencies(imu_reader
  rclcpp
  sensor_msgs
  std_msgs
  movbase2loc_msgs
)
target_link_libraries(imu_reader
  ${WIRINGPI_LIBRARY}
)

add_executable(ultrasonic_reader src/ultrasonic_reader.cpp)
ament_target_dependencies(ultrasonic_reader
  rclcpp
  sensor_msgs
  std_msgs
  movbase2loc_msgs
)
target_link_libraries(ultrasonic_reader
  ${WIRINGPI_LIBRARY}
)

add_executable(launchpad_communication src/launchpad_communication.cpp)
ament_target_dependencies(launchpad_communication
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  movbase2loc_msgs
)
include_directories(${WIRINGPI_INCLUDEDIR})


install(
  TARGETS
  imu_reader 
  launchpad_communication
  ultrasonic_reader
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
