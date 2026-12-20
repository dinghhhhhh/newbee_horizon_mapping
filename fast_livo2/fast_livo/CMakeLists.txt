cmake_minimum_required(VERSION 3.8)
project(fast_livo)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/livo_build.cmake)

find_package(ament_cmake REQUIRED)
find_package(livo_common REQUIRED)
find_package(livo_preprocess REQUIRED)
find_package(livo_imu REQUIRED)
find_package(livo_voxel_map REQUIRED)
find_package(livo_vio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(vikit_common REQUIRED)
find_package(utils REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Sophus REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)
find_package(mimalloc QUIET)

set(dependencies
  livo_common
  livo_preprocess
  livo_imu
  livo_voxel_map
  livo_vio
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  pcl_ros
  pcl_conversions
  vikit_common
  utils
  cv_bridge
  image_transport
)

add_executable(fast_livo_mapping
  src/main.cpp
  src/liv_mapping_node.cpp
  src/liv_sync.cpp
  src/liv_publish.cpp
)
target_include_directories(fast_livo_mapping PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(fast_livo_mapping ${dependencies})
target_link_libraries(fast_livo_mapping
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  Sophus::Sophus
  ${Boost_LIBRARIES}
)
livo_apply_target_options(fast_livo_mapping)

if(mimalloc_FOUND)
  target_link_libraries(fast_livo_mapping mimalloc)
endif()

install(TARGETS fast_livo_mapping DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz_cfg scripts DESTINATION share/${PROJECT_NAME})

ament_package()
