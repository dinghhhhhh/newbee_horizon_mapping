cmake_minimum_required(VERSION 3.8)
project(manifold_toolkit)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} INTERFACE Eigen3::Eigen)
if(TARGET Boost::headers)
  target_link_libraries(${PROJECT_NAME} INTERFACE Boost::headers)
else()
  target_include_directories(${PROJECT_NAME} INTERFACE ${Boost_INCLUDE_DIRS})
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}_targets
)
install(DIRECTORY include/
  DESTINATION include
)

add_executable(pose_increment examples/pose_increment.cpp)
target_link_libraries(pose_increment ${PROJECT_NAME})

add_executable(direction_tilt examples/direction_tilt.cpp)
target_link_libraries(direction_tilt ${PROJECT_NAME})

add_executable(manifold_toolkit_tests test/test_manifold.cpp)
target_link_libraries(manifold_toolkit_tests ${PROJECT_NAME})

if(BUILD_TESTING)
  add_test(NAME manifold_toolkit_tests COMMAND manifold_toolkit_tests)
endif()

ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(Eigen3 Boost)

ament_package()
