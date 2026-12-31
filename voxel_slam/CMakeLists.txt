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
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(GTSAM REQUIRED MODULE)

add_library(voxel_slam_component SHARED
  src/voxel_slam_node.cpp
  src/common/idle_wait.cpp
  src/common/slam_runtime.cpp
  src/engine/voxel_slam_engine.cpp
  src/engine/gba_handshake.cpp
  src/io/lidar_parser.cpp
  src/io/ros_convert.cpp
  src/core/slam_initialization.cpp
  src/core/slam_utilities.cpp
  src/core/voxel_slam_constructor.cpp
  src/core/voxel_slam_multi_map.cpp
  src/odometry/ekf_imu.cpp
  src/odometry/lidar_factor.cpp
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
  src/loop_closure/plane_icp.cpp
  src/loop_closure/voxel_slam_loop.cpp
  src/loop_closure/voxel_slam_loop_graph.cpp
  src/io/file_reader_writer.cpp
  src/io/result_output.cpp
  src/io/session_directory.cpp
)

target_include_directories(voxel_slam_component PRIVATE
  src
  src/common
  src/core
  src/engine
  src/odometry
  src/voxel_map
  src/descriptor
  src/loop_closure
  src/io
  ${PCL_INCLUDE_DIRS}
)
ament_target_dependencies(voxel_slam_component
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  nav_msgs
  diagnostic_msgs
  tf2_ros
  pcl_conversions
)
target_link_libraries(voxel_slam_component ${PCL_LIBRARIES} Eigen3::Eigen gtsam)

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
install(DIRECTORY launch config rviz_cfg doc cmake DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_sensor_sync
    test/test_sensor_sync.cpp
    src/odometry/sensor_sync.cpp
    src/odometry/ekf_imu.cpp
  )
  target_include_directories(test_sensor_sync PRIVATE
    src src/common src/odometry src/voxel_map ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_sensor_sync ${PCL_LIBRARIES})

  ament_add_gtest(test_imu_ekf
    test/test_imu_ekf.cpp
    src/odometry/ekf_imu.cpp
  )
  target_include_directories(test_imu_ekf PRIVATE
    src src/common src/odometry src/voxel_map ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_imu_ekf ${PCL_LIBRARIES})

  ament_add_gtest(test_lidar_parser
    test/test_lidar_parser.cpp
    src/io/lidar_parser.cpp
  )
  target_include_directories(test_lidar_parser PRIVATE
    src src/common src/io ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(test_lidar_parser sensor_msgs rclcpp)
  target_link_libraries(test_lidar_parser ${PCL_LIBRARIES})

  ament_add_gtest(test_gba_handshake
    test/test_gba_handshake.cpp
    src/engine/gba_handshake.cpp
  )
  target_include_directories(test_gba_handshake PRIVATE src src/engine)

  ament_add_gtest(test_ros_convert
    test/test_ros_convert.cpp
    src/io/ros_convert.cpp
  )
  target_include_directories(test_ros_convert PRIVATE
    src src/common src/io ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(test_ros_convert
    rclcpp nav_msgs geometry_msgs diagnostic_msgs)

  ament_add_gtest(test_idle_wait
    test/test_idle_wait.cpp
    src/common/idle_wait.cpp
  )
  target_include_directories(test_idle_wait PRIVATE src src/common)

  ament_add_gtest(test_engine_lifecycle test/test_engine_lifecycle.cpp)
  target_include_directories(test_engine_lifecycle PRIVATE
    src src/common src/core src/engine src/odometry src/voxel_map
    src/descriptor src/loop_closure src/io
    ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_engine_lifecycle voxel_slam_component ${PCL_LIBRARIES} gtsam)
  ament_target_dependencies(test_engine_lifecycle
    rclcpp rclcpp_components sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2_ros pcl_conversions)

  ament_add_gtest(test_system_reset test/test_system_reset.cpp)
  target_include_directories(test_system_reset PRIVATE
    src src/common src/core src/engine src/odometry src/voxel_map
    src/descriptor src/loop_closure src/io
    ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_system_reset voxel_slam_component ${PCL_LIBRARIES} gtsam)
  ament_target_dependencies(test_system_reset
    rclcpp rclcpp_components sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2_ros pcl_conversions)

  ament_add_gtest(test_align_gravity test/test_align_gravity.cpp)
  target_include_directories(test_align_gravity PRIVATE
    src src/common src/core src/engine src/odometry src/voxel_map
    src/descriptor src/loop_closure src/io
    ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_align_gravity voxel_slam_component ${PCL_LIBRARIES} gtsam)
  ament_target_dependencies(test_align_gravity
    rclcpp rclcpp_components sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2_ros pcl_conversions)

  ament_add_gtest(test_cut_voxel_multi
    test/test_cut_voxel_multi.cpp
    src/voxel_map/voxel_operations.cpp
    src/voxel_map/octree.cpp
    src/voxel_map/octree_operations.cpp
    src/odometry/point_with_variance.cpp
    src/odometry/lidar_factor.cpp
  )
  target_include_directories(test_cut_voxel_multi PRIVATE
    src src/common src/odometry src/voxel_map ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_cut_voxel_multi ${PCL_LIBRARIES})

  ament_add_gtest(test_save_path test/test_save_path.cpp)
  target_include_directories(test_save_path PRIVATE
    src src/common src/core src/engine src/odometry src/voxel_map
    src/descriptor src/loop_closure src/io
    ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_save_path voxel_slam_component ${PCL_LIBRARIES} gtsam)
  ament_target_dependencies(test_save_path
    rclcpp rclcpp_components sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2_ros pcl_conversions)
endif()

ament_package()
