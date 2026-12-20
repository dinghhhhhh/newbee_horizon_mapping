cmake_minimum_required(VERSION 3.8)
project(ikd_tree)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED src/ikd_tree.cpp)
target_compile_options(${PROJECT_NAME} PRIVATE -O3 -fexceptions)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} PUBLIC ${PCL_LIBRARIES} Threads::Threads)
target_compile_definitions(${PROJECT_NAME} PUBLIC ${PCL_DEFINITIONS})

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)

add_executable(basic_usage examples/basic_usage.cpp)
target_link_libraries(basic_usage ${PROJECT_NAME})

add_executable(ikd_tree_tests test/test_ikd_tree.cpp)
target_link_libraries(ikd_tree_tests ${PROJECT_NAME})

if(BUILD_TESTING)
  add_test(NAME ikd_tree_tests COMMAND ikd_tree_tests)
endif()

ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(PCL)

ament_package()
