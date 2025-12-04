cmake_minimum_required(VERSION 3.5)
project(my_arming_client)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mavros_msgs REQUIRED)

add_executable(arming_client src/arming_client.cpp)
ament_target_dependencies(arming_client rclcpp mavros_msgs)

install(TARGETS
  arming_client
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

