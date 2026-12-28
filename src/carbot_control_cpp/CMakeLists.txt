cmake_minimum_required(VERSION 3.8)
project(carbot_control_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_srvs REQUIRED)

set(RDK_IMU_ROOT "/root/tros_ws/third_party/rdk_imu_library" CACHE PATH "RDK IMU library root")
find_path(RDK_IMU_INCLUDE_DIR rdk_imu_module.h PATHS "${RDK_IMU_ROOT}/include" REQUIRED)
set(RDK_IMU_LIBRARY_STATIC "${RDK_IMU_ROOT}/lib/librdk_imu_module_data.a")
if(NOT EXISTS "${RDK_IMU_LIBRARY_STATIC}")
  message(FATAL_ERROR "Missing RDK IMU static library: ${RDK_IMU_LIBRARY_STATIC}")
endif()

add_executable(carbot_control_node src/carbot_control_node.cpp)
ament_target_dependencies(carbot_control_node rclcpp geometry_msgs std_msgs rcl_interfaces)

add_executable(imu_attitude_node src/imu_attitude_node.cpp)
target_include_directories(imu_attitude_node PRIVATE "${RDK_IMU_INCLUDE_DIR}")
ament_target_dependencies(imu_attitude_node rclcpp geometry_msgs std_msgs)
target_link_libraries(imu_attitude_node "${RDK_IMU_LIBRARY_STATIC}" dl pthread)

add_executable(wheel_odometry_node src/wheel_odometry_node.cpp)
ament_target_dependencies(wheel_odometry_node rclcpp std_msgs std_srvs)

add_executable(inertial_path_node src/inertial_path_node.cpp)
ament_target_dependencies(inertial_path_node rclcpp geometry_msgs std_msgs std_srvs rcl_interfaces)

install(TARGETS carbot_control_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS imu_attitude_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS wheel_odometry_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS inertial_path_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_vision_delay test/test_vision_delay.cpp)
  add_test(NAME vision_delay COMMAND test_vision_delay)
endif()

ament_package()
