cmake_minimum_required(VERSION 3.8)
project(dynamic_cloud)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(Eigen3 REQUIRED)

add_library(dynamic_cloud SHARED src/dynamic_cloud.cpp)

target_include_directories(dynamic_cloud PUBLIC include)

target_link_libraries(dynamic_cloud
  pcl_common
  pcl_io
  pcl_filters
  Eigen3::Eigen
)

ament_target_dependencies(dynamic_cloud
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  pcl_conversions
)

rclcpp_components_register_node(dynamic_cloud
  PLUGIN "srm_radar::DynamicCloudNode"
  EXECUTABLE dynamic_cloud_node
)

install(TARGETS dynamic_cloud dynamic_cloud_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/dynamic_cloud
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
