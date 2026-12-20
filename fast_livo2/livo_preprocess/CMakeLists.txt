cmake_minimum_required(VERSION 3.8)
project(livo_preprocess)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/livo_build.cmake)

find_package(ament_cmake REQUIRED)
find_package(livox_preprocess REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} INTERFACE livox_preprocess)
target_link_libraries(${PROJECT_NAME} INTERFACE livox_preprocess::livox_preprocess)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}_targets)

ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(livox_preprocess)

ament_package()
