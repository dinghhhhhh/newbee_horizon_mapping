cmake_minimum_required(VERSION 3.8)
project(livo_preprocess)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/livo_build.cmake)

find_package(ament_cmake REQUIRED)
find_package(livo_common REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)

add_library(${PROJECT_NAME} src/mid360s_preprocessor.cpp src/mid360s_feature.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} livo_common pcl_conversions sensor_msgs)
target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
livo_apply_target_options(${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(livo_common pcl_conversions sensor_msgs)

ament_package()
