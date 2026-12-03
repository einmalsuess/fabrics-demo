cmake_minimum_required(VERSION 3.16)
project(core VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(motion REQUIRED)

add_library(${PROJECT_NAME}
  src/command_adapter.cpp
  src/config.cpp
  src/fsm.cpp
  src/grasp.cpp
  src/reference.cpp
  src/safety.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen yaml-cpp motion::motion)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 yaml-cpp motion)

if(BUILD_TESTING)
  foreach(test_name config reference fsm grasp safety command_adapter)
    ament_add_gtest(test_${test_name} test/test_${test_name}.cpp)
    target_link_libraries(test_${test_name} ${PROJECT_NAME})
    target_compile_definitions(test_${test_name} PRIVATE
      PHASE3_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/data/baseline.yaml"
      PHASE3_BAD_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/bad_config.yaml")
  endforeach()
  target_compile_definitions(test_fsm PRIVATE
    FSM_REFERENCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/data/state_machine_cases.json")
endif()

ament_package()
