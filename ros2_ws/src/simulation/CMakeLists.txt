cmake_minimum_required(VERSION 3.16)
project(simulation)

find_package(ament_cmake REQUIRED)
find_package(interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mujoco_ros2_control_plugins REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)

add_library(simulation_plugins SHARED
  src/contact_plugin.cpp
  src/dynamic_scene_plugin.cpp
  src/ground_truth_plugin.cpp
)
target_compile_features(simulation_plugins PUBLIC cxx_std_17)
target_link_libraries(simulation_plugins PUBLIC
  ${interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${mujoco_ros2_control_plugins_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${std_msgs_TARGETS})
pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins plugins.xml)

add_library(sensor_effects src/sensor_effects.cpp)
target_compile_features(sensor_effects PUBLIC cxx_std_17)
target_include_directories(sensor_effects PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(sensor_effects PUBLIC ${OpenCV_LIBS})
target_link_libraries(sensor_effects PUBLIC
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

add_executable(sensor_effects_node src/sensor_effects_node.cpp)
target_compile_features(sensor_effects_node PUBLIC cxx_std_17)
target_link_libraries(sensor_effects_node PUBLIC sensor_effects)
target_link_libraries(sensor_effects_node PUBLIC
  ${geometry_msgs_TARGETS}
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS})

install(TARGETS simulation_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS sensor_effects EXPORT export_sensor_effects
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS sensor_effects_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(FILES plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sensor_effects test/test_sensor_effects.cpp)
  target_link_libraries(test_sensor_effects sensor_effects)
endif()

ament_export_targets(export_sensor_effects HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs sensor_msgs)
ament_export_dependencies(OpenCV)

ament_package()
