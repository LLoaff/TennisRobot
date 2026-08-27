cmake_minimum_required(VERSION 3.8)
project(ascamera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

add_compile_options(-std=c++17)

# ARM
# SET(CROSS_COMPILE arm-linux-gnueabihf)
# SET(CROSS_COMPILE aarch64-linux-gnu)

if(CROSS_COMPILE)
if (${CROSS_COMPILE} MATCHES "aarch64")
SET(CMAKE_SYSTEM_PROCESSOR aarch64)
else()
SET(CMAKE_SYSTEM_PROCESSOR arm)
endif()
SET(CMAKE_C_COMPILER ${CROSS_COMPILE}-gcc)
SET(CMAKE_CXX_COMPILER ${CROSS_COMPILE}-g++)
SET(CMAKE_STRIP ${CROSS_COMPILE}-strip)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL COMPONENTS common REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# find_package(tf2_geometry_msgs REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/libs/include
)

set(ASCAMERA_LIB_ROOT /usr/local/lib/Yabo_camera)

if(CROSS_COMPILE)
set(ASCAMERA_VENDOR_LIB_ARCH ${CROSS_COMPILE})
elseif(CMAKE_LIBRARY_ARCHITECTURE AND EXISTS "${ASCAMERA_LIB_ROOT}/${CMAKE_LIBRARY_ARCHITECTURE}")
set(ASCAMERA_VENDOR_LIB_ARCH ${CMAKE_LIBRARY_ARCHITECTURE})
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
set(ASCAMERA_VENDOR_LIB_ARCH x86_64-linux-gnu)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
set(ASCAMERA_VENDOR_LIB_ARCH aarch64-linux-gnu)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|armv7l|armv7|armhf)$")
set(ASCAMERA_VENDOR_LIB_ARCH arm-linux-gnueabihf)
else()
message(FATAL_ERROR "Unsupported system architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

set(ASCAMERA_VENDOR_LIB_DIR ${ASCAMERA_LIB_ROOT}/${ASCAMERA_VENDOR_LIB_ARCH})
if(NOT EXISTS "${ASCAMERA_VENDOR_LIB_DIR}")
message(FATAL_ERROR "Vendor library directory not found: ${ASCAMERA_VENDOR_LIB_DIR}")
endif()
message(STATUS "ascamera vendor library arch: ${ASCAMERA_VENDOR_LIB_ARCH}")
message(STATUS "ascamera vendor library dir: ${ASCAMERA_VENDOR_LIB_DIR}")

link_directories(
  ${ASCAMERA_VENDOR_LIB_DIR}
)

add_executable(
  ascamera_node 
  src/ascamera_node.cpp 
  src/CameraPublisher.cpp 
  src/CameraSrv.cpp 
  src/Camera.cpp
  src/TfTreeFrameIdInfo.cpp
  )
ament_target_dependencies(ascamera_node rclcpp std_msgs sensor_msgs pcl_conversions geometry_msgs tf2 tf2_ros)
target_link_libraries(ascamera_node
  ${PCL_LIBRARIES}
)

target_include_directories(ascamera_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(ascamera_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
set_target_properties(ascamera_node PROPERTIES
  BUILD_RPATH "${ASCAMERA_VENDOR_LIB_DIR}"
  INSTALL_RPATH "${ASCAMERA_VENDOR_LIB_DIR}"
)

## Specify libraries to link a library or executable target against
target_link_libraries(ascamera_node
  AngstrongCameraSdk
  zmq
  Filt
  asuvc
  asusb
  turbojpeg
  alg_kunlun
  jpeg
  AngKondyorArith
  ${PCL_LIBRARIES}
)

install(TARGETS ascamera_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY configurationfiles
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
