cmake_minimum_required(VERSION 3.8)
project(swerve_drive_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

generate_parameter_library(swerve_drive_controller_parameters
  src/swerve_drive_controller_parameter.yaml
)

add_library(swerve_drive_controller SHARED
  src/swerve_drive_controller.cpp
  src/kinematics.cpp
  src/odometry.cpp
)

target_include_directories(swerve_drive_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(swerve_drive_controller
  swerve_drive_controller_parameters
)

ament_target_dependencies(swerve_drive_controller
  controller_interface
  geometry_msgs
  hardware_interface
  nav_msgs
  realtime_tools
  tf2
  tf2_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(
  controller_interface
  swerve_drive_plugin.xml
)

install(
  TARGETS swerve_drive_controller
  EXPORT export_swerve_drive_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS swerve_drive_controller_parameters
  EXPORT export_swerve_drive_controller
)

ament_export_targets(export_swerve_drive_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(generate_parameter_library REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  ament_add_gmock(test_odometry
    test/test_odometry.cpp
  )

  target_link_libraries(test_odometry
    swerve_drive_controller
  )

  ament_add_gmock(test_kinematics
    test/test_kinematics.cpp
  )

  target_link_libraries(test_kinematics
    swerve_drive_controller
  )

  ament_add_gmock(test_swerve_drive_controller
    test/test_swerve_drive_controller.cpp
  )

  target_link_libraries(test_swerve_drive_controller
    swerve_drive_controller
  )

  ament_target_dependencies(test_swerve_drive_controller
    controller_interface
    hardware_interface
    rclcpp
    rclcpp_lifecycle
  )

  add_rostest_with_parameters_gmock(test_load_swerve_drive_controller
    test/test_load_swerve_drive_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test/config/test_swerve_drive_controller.yaml
  )

  ament_target_dependencies(test_load_swerve_drive_controller
    controller_manager
    ros2_control_test_assets
  )
endif()

ament_package()
