cmake_minimum_required(VERSION 3.16)
project(motion VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../../cmake")
include(FetchCasadi)

add_library(
  motion
  src/differential_geometry.cpp
  src/leaves.cpp
  src/obstacle_slots.cpp
  src/panda_kinematics.cpp
  src/planner.cpp
)
target_compile_features(motion PUBLIC cxx_std_17)
set_target_properties(motion PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(
  motion
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(motion PUBLIC Eigen3::Eigen ${DYNAMIC_FABRICS_CASADI_TARGET})

install(DIRECTORY include/ DESTINATION include)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
install(
  TARGETS motion
  EXPORT export_motion
)

ament_export_targets(export_motion HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(Eigen3 casadi)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_types test/test_types.cpp)
  target_link_libraries(test_types motion)

  ament_add_gtest(test_panda_kinematics test/test_panda_kinematics.cpp)
  target_link_libraries(test_panda_kinematics motion)
  target_compile_definitions(
    test_panda_kinematics
    PRIVATE MOTION_REFERENCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/data/reference_vectors.json"
  )

  ament_add_gtest(test_differential_geometry test/test_differential_geometry.cpp)
  target_link_libraries(test_differential_geometry motion)

  ament_add_gtest(test_leaves test/test_leaves.cpp)
  target_link_libraries(test_leaves motion)

  ament_add_gtest(test_obstacle_slots test/test_obstacle_slots.cpp)
  target_link_libraries(test_obstacle_slots motion)

  ament_add_gtest(test_planner_parity test/test_planner_parity.cpp)
  target_link_libraries(test_planner_parity motion)
  target_compile_definitions(
    test_planner_parity
    PRIVATE MOTION_REFERENCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/data/reference_vectors.json"
  )

  ament_add_gtest(test_planner_performance test/test_planner_performance.cpp)
  target_link_libraries(test_planner_performance motion)
  target_compile_definitions(
    test_planner_performance
    PRIVATE CMAKE_SYSTEM_PROCESSOR_VALUE="${CMAKE_SYSTEM_PROCESSOR}"
  )
endif()

ament_package()
