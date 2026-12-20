cmake_minimum_required(VERSION 3.8)
project(livo_common)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/livo_build.cmake)

find_package(ament_cmake REQUIRED)
find_package(utils REQUIRED)
find_package(vikit_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Sophus REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} INTERFACE
  utils::utils
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  Sophus::Sophus
)
ament_target_dependencies(${PROJECT_NAME} INTERFACE utils vikit_common rclcpp sensor_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}_targets)

ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(utils vikit_common rclcpp sensor_msgs Eigen3 PCL OpenCV Sophus)

ament_package()
