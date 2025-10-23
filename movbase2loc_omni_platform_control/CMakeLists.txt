cmake_minimum_required(VERSION 3.8)
project(movbase2loc_omni_platform_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(movbase2loc_msgs REQUIRED) 
find_package(std_srvs REQUIRED)

find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(
  include
)

add_executable(odom_encoder_generator src/odom_encoder_generator.cpp)
ament_target_dependencies(odom_encoder_generator rclcpp movbase2loc_msgs std_srvs Eigen3)

add_executable(inverse_control src/inverse_control.cpp)
ament_target_dependencies(inverse_control rclcpp movbase2loc_msgs std_srvs Eigen3)

install(
  TARGETS
  odom_encoder_generator
  inverse_control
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
