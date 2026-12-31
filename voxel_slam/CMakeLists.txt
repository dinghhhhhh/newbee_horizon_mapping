cmake_minimum_required(VERSION 3.14)
project(voxel_slam)

if(NOT "$ENV{ROS_DISTRO}" STREQUAL "jazzy")
  message(FATAL_ERROR "voxel_slam only supports ROS 2 Jazzy, current ROS_DISTRO is '$ENV{ROS_DISTRO}'")
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-O3 -pthread)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_path(GTSAM_INCLUDE_DIR
  NAMES gtsam/nonlinear/ISAM2.h
  PATHS /usr/include
  REQUIRED)
find_library(GTSAM_LIBRARY
  NAMES gtsam
  PATHS /usr/lib /usr/lib/x86_64-linux-gnu
  REQUIRED)

add_library(voxel_slam_component SHARED
  src/voxel_slam_node.cpp
  src/common/slam_runtime.cpp
  src/engine/voxel_slam_engine.cpp
  src/core/slam_initialization.cpp
  src/core/slam_utilities.cpp
  src/core/voxel_slam_constructor.cpp
  src/core/voxel_slam_multi_map.cpp
  src/odometry/ekf_imu.cpp
  src/odometry/lidar_factor.cpp
  src/odometry/odometry_frontend.cpp
  src/odometry/point_variance.cpp
  src/odometry/point_with_variance.cpp
  src/odometry/preintegration.cpp
  src/odometry/sensor_sync.cpp
  src/odometry/voxel_slam_estimation.cpp
  src/odometry/voxel_slam_odometry.cpp
  src/voxel_map/ba_optimizer.cpp
  src/voxel_map/ba_optimizer_gravity.cpp
  src/voxel_map/octree.cpp
  src/voxel_map/octree_gba.cpp
  src/voxel_map/octree_operations.cpp
  src/voxel_map/voxel_operations.cpp
  src/voxel_map/voxel_slam_gba.cpp
  src/descriptor/btc_config.cpp
  src/descriptor/std_descriptor_binary.cpp
  src/descriptor/std_descriptor_match.cpp
  src/descriptor/std_descriptor_plane.cpp
  src/descriptor/std_descriptor_public.cpp
  src/loop/loop_closer.cpp
  src/loop_closure/plane_icp.cpp
  src/loop_closure/voxel_slam_loop.cpp
  src/loop_closure/voxel_slam_loop_graph.cpp
  src/global/global_mapper.cpp
  src/io/file_reader_writer.cpp
  src/io/result_output.cpp
)

target_include_directories(voxel_slam_component PRIVATE
  src
  src/common
  src/core
  src/engine
  src/odometry
  src/mapping
  src/voxel_map
  src/descriptor
  src/loop
  src/loop_closure
  src/global
  src/io
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)
ament_target_dependencies(voxel_slam_component
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  tf2_ros
  pcl_conversions
)
target_link_libraries(voxel_slam_component ${PCL_LIBRARIES} ${GTSAM_LIBRARY})

rclcpp_components_register_node(voxel_slam_component
  PLUGIN "VoxelSlamNode"
  EXECUTABLE voxelslam
  EXECUTOR MultiThreadedExecutor
)

install(TARGETS voxel_slam_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY launch config rviz_cfg doc DESTINATION share/${PROJECT_NAME})

ament_package()
