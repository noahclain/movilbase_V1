cmake_minimum_required(VERSION 3.8)
project(movbase2loc_gazebo_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(movbase2loc_msgs REQUIRED)
find_package(controller_manager REQUIRED)
#find_package(ros_gz REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(ros_gz_sim REQUIRED)


# add_executable(movbase2loc_gazebo_sim_node src/movbase2loc_gazebo_sim_node.cpp)
# target_compile_features(movbase2loc_gazebo_sim_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
add_executable(diff_fake_sensors_actuators src/diff_fake_sensors_actuators.cpp)
ament_target_dependencies(diff_fake_sensors_actuators
  rclcpp
  sensor_msgs
  std_msgs
  movbase2loc_msgs
  # ros2_control
  # ros2_controllers
)
add_executable(omni_fake_sensors_actuators src/omni_fake_sensors_actuators.cpp)
ament_target_dependencies(omni_fake_sensors_actuators
  rclcpp
  sensor_msgs
  std_msgs
  movbase2loc_msgs
)

target_include_directories(omni_fake_sensors_actuators PUBLIC include)
target_include_directories(diff_fake_sensors_actuators PUBLIC include)
# target_include_directories(movbase2loc_gazebo_sim_node PUBLIC include)


install(
  TARGETS 
  omni_fake_sensors_actuators
  diff_fake_sensors_actuators
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
  launch
  worlds
  config
  models
  DESTINATION share/${PROJECT_NAME}/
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
