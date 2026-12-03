cmake_minimum_required(VERSION 3.16)
project(bringup VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(motion REQUIRED)
find_package(core REQUIRED)
find_package(interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(OpenSSL REQUIRED)

add_library(${PROJECT_NAME}
  src/controller_bootstrap.cpp
  src/evaluation_accumulator.cpp
  src/planner_helpers.cpp
  src/state_provider.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  OpenSSL::Crypto
  motion::motion
  core::core)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${control_msgs_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  ${rclcpp_TARGETS})

add_executable(planner_node src/planner_node.cpp)
target_compile_features(planner_node PUBLIC cxx_std_17)
target_link_libraries(planner_node PUBLIC ${PROJECT_NAME})
target_link_libraries(planner_node PUBLIC
  ${control_msgs_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_action_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${trajectory_msgs_TARGETS})

add_executable(evaluator_node src/evaluator_node.cpp)
target_compile_features(evaluator_node PUBLIC cxx_std_17)
target_link_libraries(evaluator_node PUBLIC ${PROJECT_NAME})
target_link_libraries(evaluator_node PUBLIC
  ${control_msgs_TARGETS}
  ${interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})

add_executable(controller_bootstrap_node src/controller_bootstrap_node.cpp)
target_compile_features(controller_bootstrap_node PUBLIC cxx_std_17)
target_link_libraries(controller_bootstrap_node PUBLIC ${PROJECT_NAME})
target_link_libraries(controller_bootstrap_node PUBLIC
  ${controller_manager_msgs_TARGETS}
  ${rclcpp_TARGETS})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
add_executable(camera_trigger_node src/camera_trigger_node.cpp)
target_compile_features(camera_trigger_node PRIVATE cxx_std_17)
target_link_libraries(camera_trigger_node PRIVATE
  ${rclcpp_TARGETS} ${rosgraph_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})

install(TARGETS camera_trigger_node planner_node evaluator_node
  controller_bootstrap_node DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 motion core)

if(BUILD_TESTING)
  foreach(test_name state_provider planner_helpers evaluator controller_bootstrap)
    ament_add_gtest(test_${test_name} test/test_${test_name}.cpp)
    target_link_libraries(test_${test_name} ${PROJECT_NAME})
    target_compile_definitions(test_${test_name} PRIVATE
      PHASE3_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../core/test/data/baseline.yaml")
  endforeach()
endif()

ament_package()
