cmake_minimum_required(VERSION 3.8)
project(hik_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)

add_executable(hik_camera_node src/hik_camera_node.cpp)

target_include_directories(hik_camera_node PUBLIC include)
target_include_directories(hik_camera_node SYSTEM PRIVATE /opt/MVS/include)

ament_target_dependencies(hik_camera_node
  rclcpp
  sensor_msgs
  cv_bridge
)

target_link_libraries(hik_camera_node
  opencv_core
  /opt/MVS/lib/64/libMvCameraControl.so
)

set_target_properties(hik_camera_node PROPERTIES
  BUILD_RPATH "/opt/MVS/lib/64"
  INSTALL_RPATH "/opt/MVS/lib/64"
)

install(TARGETS hik_camera_node
  DESTINATION lib/hik_camera
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/hik_camera/config
)

ament_package()
