cmake_minimum_required(VERSION 3.8)
project(mujoco_simulate)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)
find_package(wit_imu_msgs REQUIRED)

set(MUJOCO_ROOT "" CACHE PATH "MuJoCo installation root")
set(MUJOCO_BUNDLED_LIB "${CMAKE_CURRENT_SOURCE_DIR}/lib/libmujoco.so.3.5.1")

find_path(MUJOCO_INCLUDE_DIR
  NAMES mujoco/mujoco.h
  HINTS
    ${MUJOCO_ROOT}/include
    $ENV{MUJOCO_ROOT}/include
    /home/loaf/mujoco/include
    /home/loaf/mujoco-3.3.0/include
)

if(EXISTS "${MUJOCO_BUNDLED_LIB}")
  set(MUJOCO_LIB "${MUJOCO_BUNDLED_LIB}")
else()
  find_library(MUJOCO_LIB
    NAMES mujoco libmujoco.so.3.5.1
    HINTS
      ${MUJOCO_ROOT}/lib
      ${MUJOCO_ROOT}/build/lib
      $ENV{MUJOCO_ROOT}/lib
      $ENV{MUJOCO_ROOT}/build/lib
      /home/loaf/mujoco/lib
      /home/loaf/mujoco/build/lib
      /home/loaf/mujoco-3.3.0/lib
  )
endif()

if(NOT MUJOCO_INCLUDE_DIR)
  message(FATAL_ERROR "Could not find mujoco/mujoco.h. Set MUJOCO_ROOT to your MuJoCo install path.")
endif()

if(NOT MUJOCO_LIB)
  message(FATAL_ERROR "Could not find libmujoco. Put libmujoco.so.3.5.1 in this package's lib/ directory or set MUJOCO_ROOT.")
endif()

include_directories(${MUJOCO_INCLUDE_DIR} ${PROJECT_SOURCE_DIR}/include 
/usr/include/glib-2.0
/usr/lib/x86_64-linux-gnu/glib-2.0/include
)

add_executable(simulate src/basic.cc src/control.cpp)

ament_target_dependencies(simulate
  rclcpp
  sensor_msgs
  cv_bridge
  nav_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  rosgraph_msgs
  builtin_interfaces
  ament_index_cpp
  OpenCV
  wit_imu_msgs
)

include_directories(
    ${MUJOCO_INCLUDE_DIR}
    ${PROJECT_SOURCE_DIR}/include
    /usr/include/glib-2.0
    /usr/lib/x86_64-linux-gnu/glib-2.0/include
    ${OpenCV_INCLUDE_DIRS}  
    rclcpp
)
target_link_libraries(simulate ${MUJOCO_LIB} glut GL GLU glfw ${OpenCV_LIBS})

install(TARGETS simulate 
DESTINATION lib/${PROJECT_NAME})

install(FILES "${MUJOCO_LIB}"
DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include model launch
DESTINATION share/${PROJECT_NAME})


set_target_properties(simulate PROPERTIES
    INSTALL_RPATH "\$ORIGIN" 
    BUILD_WITH_INSTALL_RPATH TRUE
)
ament_package()
