cmake_minimum_required(VERSION 3.5)
project(turn_on_wit_robot)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)                       
find_package(std_msgs REQUIRED)                       
find_package(wit_imu_msgs REQUIRED)                       

set(CSERIALPORT_INCLUDE_DIR "/usr/local/include/CSerialPort")
set(CSERIALPORT_LIBRARY "/usr/local/lib/libcserialport.so")

include_directories(
  include
  ${INCLUDE_DIRS}
)


add_executable(base_node src/main.cpp src/serial.cpp)

target_link_libraries(base_node
cserialport
)
  

ament_target_dependencies(base_node
  geometry_msgs
  rclcpp
  wit_imu_msgs
)
install(TARGETS
  base_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY 
  launch config 
  DESTINATION share/${PROJECT_NAME}
) 

ament_package()
