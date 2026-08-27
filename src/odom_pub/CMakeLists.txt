cmake_minimum_required(VERSION 3.8)
project(odom_pub)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(wit_imu_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

include_directories( ${PROJECT_SOURCE_DIR}/include )

add_executable(estimate 
src/Estimator.cpp 
)

ament_target_dependencies(estimate
  rclcpp
  wit_imu_msgs
  tf2_ros
  tf2
  nav_msgs
)

include_directories(
  ${PROJECT_SOURCE_DIR}/include
)

install(TARGETS estimate 
DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY include
DESTINATION share/${PROJECT_NAME})


ament_package()
