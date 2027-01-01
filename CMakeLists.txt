cmake_minimum_required(VERSION 3.16)
project(wolf_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)

set(dependencies
  builtin_interfaces controller_interface diagnostic_msgs geometry_msgs hardware_interface
  nav_msgs pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs std_srvs
  tf2 tf2_eigen tf2_ros wolf_controller_core
  wolf_controller_utils wolf_estimation wolf_msgs wolf_wbid)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(wolf_controller SHARED
  src/ros2/controller_wrapper.cpp src/ros2/controller_plugin.cpp)
target_include_directories(wolf_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/ros2>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wolf_controller ${dependencies})

# Visualization is a separate executable. Keep its GUI/runtime dependencies
# out of the controller plugin hosted by a headless controller manager.
find_package(rviz_visual_tools REQUIRED)
add_executable(plot_node src/ros2/plot_node.cpp)
ament_target_dependencies(plot_node
  builtin_interfaces geometry_msgs rclcpp rviz_visual_tools sensor_msgs wolf_msgs)

if(BUILD_TESTING)
  enable_testing()
  find_package(urdf REQUIRED)
  find_package(srdfdom REQUIRED)
  add_executable(mpc_contract_test test/mpc_contract_test.cpp)
  target_include_directories(mpc_contract_test PRIVATE include/ros2)
  add_test(NAME mpc_contract_test COMMAND mpc_contract_test)
  add_executable(controller_lifecycle_test test/controller_lifecycle_test.cpp)
  ament_target_dependencies(controller_lifecycle_test
    controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle std_srvs wolf_msgs geometry_msgs nav_msgs urdf srdfdom)
  add_test(NAME controller_lifecycle_test COMMAND controller_lifecycle_test)
  set_tests_properties(controller_lifecycle_test PROPERTIES TIMEOUT 20)
  set(WOLF_CONTROLLER_TEST_URDF "" CACHE FILEPATH "Optional robot URDF for native lifecycle validation")
  set(WOLF_CONTROLLER_TEST_SRDF "" CACHE FILEPATH "Optional robot SRDF for native lifecycle validation")
  if(WOLF_CONTROLLER_TEST_URDF AND WOLF_CONTROLLER_TEST_SRDF)
    add_test(NAME controller_model_lifecycle_test COMMAND controller_lifecycle_test
      ${WOLF_CONTROLLER_TEST_URDF} ${WOLF_CONTROLLER_TEST_SRDF})
    set_tests_properties(controller_model_lifecycle_test PROPERTIES TIMEOUT 60)
    add_executable(controller_command_test test/controller_command_test.cpp)
    target_include_directories(controller_command_test PRIVATE include/ros2)
    target_link_libraries(controller_command_test wolf_controller)
    ament_target_dependencies(controller_command_test ${dependencies})
    add_test(NAME controller_command_test COMMAND controller_command_test
      ${WOLF_CONTROLLER_TEST_URDF} ${WOLF_CONTROLLER_TEST_SRDF})
    set_tests_properties(controller_command_test PROPERTIES TIMEOUT 20)
  endif()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ros2_bringup_test test/test_ros2_bringup.py)
endif()

install(DIRECTORY include/ros2/${PROJECT_NAME} DESTINATION include)
install(TARGETS wolf_controller plot_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch resources rviz plotjuggler DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/ros2/keyboard_node DESTINATION lib/${PROJECT_NAME})
pluginlib_export_plugin_description_file(controller_interface wolf_controller_plugin.xml)
ament_export_dependencies(${dependencies})
ament_export_include_directories(include)
ament_export_libraries(wolf_controller)
ament_package()
