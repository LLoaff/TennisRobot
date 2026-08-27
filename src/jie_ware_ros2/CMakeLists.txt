cmake_minimum_required(VERSION 3.8)
project(jie_ware_ros2)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(lidar_loc
  src/lidar_loc.cpp
)

target_include_directories(lidar_loc PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(lidar_loc
  cv_bridge
  geometry_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

target_link_libraries(lidar_loc
  ${OpenCV_LIBS}
)

install(TARGETS lidar_loc
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
