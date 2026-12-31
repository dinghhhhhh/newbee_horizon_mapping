cmake_minimum_required(VERSION 3.14)
project(pointcloud_map_loader)

find_package(newbee_cmake REQUIRED)
newbee_package()

find_package(PCL REQUIRED COMPONENTS common io filters)

ament_auto_add_library(pointcloud_map_loader_node SHARED
  src/pointcloud_map_loader_node.cpp
  src/pointcloud_map_loader.cpp
  src/partial_map_loader.cpp
  src/differential_map_loader.cpp
  src/selected_map_loader.cpp
  src/utils.cpp
)
target_link_libraries(pointcloud_map_loader_node ${PCL_LIBRARIES})

# yaml-cpp 0.7 (Ubuntu 22.04) defines only yaml-cpp, 0.8 defines yaml-cpp::yaml-cpp. The exported
# library must name the target that exists, because its consumers get it from find_package(yaml-cpp).
if(TARGET yaml-cpp::yaml-cpp)
  set(_yaml_cpp_target yaml-cpp::yaml-cpp)
else()
  set(_yaml_cpp_target yaml-cpp)
endif()

target_link_libraries(pointcloud_map_loader_node ${_yaml_cpp_target} fmt::fmt)

target_include_directories(pointcloud_map_loader_node
  SYSTEM PUBLIC
  ${PCL_INCLUDE_DIRS}
)

newbee_agnocast_wrapper_register_node(pointcloud_map_loader_node
  PLUGIN "newbee::map_loader::PointCloudMapLoaderNode"
  EXECUTABLE newbee_pointcloud_map_loader
  ROS2_EXECUTOR SingleThreadedExecutor
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
)

if(BUILD_TESTING)
  if(NOT (DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1"))
    add_launch_test(
      test/pointcloud_map_loader_metadata_launch.test.py
      TIMEOUT "30"
    )
  endif()

  function(add_testcase filepath)
    get_filename_component(filename ${filepath} NAME)
    string(REGEX REPLACE ".cpp" "" test_name ${filename})
    ament_add_gmock(${test_name} ${filepath})
    target_include_directories(${test_name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(${test_name} ${${PROJECT_NAME}_LIBRARIES})
    target_link_libraries(${test_name} yaml-cpp)
    target_link_libraries(${test_name} ${newbee_utils_system_TARGETS})
  endfunction()

  find_package(ament_lint_auto REQUIRED)
  find_package(newbee_utils_system REQUIRED)
  ament_lint_auto_find_test_dependencies()
  add_testcase(test/pointcloud_map_loader/test_cylinder_box_overlap.cpp)
  add_testcase(test/pointcloud_map_loader/test_replace_with_absolute_path.cpp)
  add_testcase(test/pointcloud_map_loader/test_load_pcd_metadata.cpp)
  add_testcase(test/pointcloud_map_loader/test_pointcloud_map_loader.cpp)
  add_testcase(test/pointcloud_map_loader/test_partial_map_loader.cpp)
  add_testcase(test/pointcloud_map_loader/test_differential_map_loader.cpp)
  add_testcase(test/pointcloud_map_loader/test_selected_map_loader.cpp)
  if(NOT "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
    add_testcase(test/pointcloud_map_loader/test_pointcloud_map_loader_node.cpp)
  endif()
endif()

newbee_ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
