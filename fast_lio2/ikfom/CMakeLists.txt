cmake_minimum_required(VERSION 3.8)
project(ikfom)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(manifold_toolkit REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} INTERFACE
  manifold_toolkit::manifold_toolkit
  Eigen3::Eigen
)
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

add_executable(euclidean_tracking examples/euclidean_tracking.cpp)
target_link_libraries(euclidean_tracking ${PROJECT_NAME})

add_executable(rotation_tracking examples/rotation_tracking.cpp)
target_link_libraries(rotation_tracking ${PROJECT_NAME})

add_executable(ikfom_tests test/test_ikfom.cpp)
target_link_libraries(ikfom_tests ${PROJECT_NAME})

if(BUILD_TESTING)
  add_test(NAME ikfom_tests COMMAND ikfom_tests)
endif()

ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(manifold_toolkit Eigen3 Boost)

ament_package()
