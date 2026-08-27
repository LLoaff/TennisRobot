cmake_minimum_required(VERSION 3.8)
project(control_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(wit_imu_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(std_msgs REQUIRED)

include_directories( ${PROJECT_SOURCE_DIR}/include )

add_executable(control 
src/main.cpp src/componment.cpp src/communicate.cpp src/control_frame.cpp
src/FSM/fsm.cpp src/FSM/fsm_state.cpp src/FSM/Collect_state.cpp src/FSM/Detect_state.cpp src/FSM/Nav_to_state.cpp 
src/FSM/Inseption.cpp
src/Low/lowcmd.cpp
)

ament_target_dependencies(control
  rclcpp
  vision_msgs
  nav2_msgs
  rclcpp_action
  wit_imu_msgs
  tf2_ros
  tf2
  std_msgs
)

include_directories(
  ${PROJECT_SOURCE_DIR}/include
)

install(TARGETS control 
DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY include launch config
DESTINATION share/${PROJECT_NAME})



ament_package()
