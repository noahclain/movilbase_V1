cmake_minimum_required(VERSION 3.8)
project(movbase2loc_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(movbase2loc_msgs REQUIRED) 
find_package(std_srvs REQUIRED)


include_directories(
  include
)

add_executable(ultrasonic_scan src/ultrasonic_scan.cpp)
ament_target_dependencies(ultrasonic_scan rclcpp movbase2loc_msgs std_srvs)

add_executable(emergency_manager src/emergency_manager.cpp)
ament_target_dependencies(emergency_manager rclcpp movbase2loc_msgs std_srvs)

add_executable(reference_trajectory src/reference_trajectory.cpp)
ament_target_dependencies(reference_trajectory rclcpp movbase2loc_msgs std_srvs)


install(
  TARGETS
  ultrasonic_scan
  emergency_manager
  reference_trajectory
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
  launch
  config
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
