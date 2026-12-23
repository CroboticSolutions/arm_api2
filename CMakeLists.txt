cmake_minimum_required(VERSION 3.10)
project(arm_api2)

# Silence CMP0167 dev warnings from MoveIt config extras that still call
# find_package(Boost): use Boost's own CMake config instead of the removed
# FindBoost module.
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# geometric_shapes (pulled in transitively by moveit_core) exports a link
# interface to random_numbers::random_numbers; that imported target only
# resolves if this package has also called find_package(random_numbers)
# itself, otherwise geometric_shapesConfig.cmake fails at generate time.
find_package(random_numbers REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(joy REQUIRED)
find_package(moveit_servo REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(arm_api2_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
# moveit2_iface uses yaml-cpp directly; don't rely on it arriving transitively through MoveIt
# (true only when the system libyaml-cpp-dev is installed). The vendor sets yaml-cpp_DIR.
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(ament_cmake_python REQUIRED)

# include headers
include_directories(include)

# Build moveit2_iface
# Pure logic (no node): unit tested in test/
add_library(arm_api2_logic STATIC src/motion_logic.cpp src/motion_log.cpp src/task_logic.cpp)
target_include_directories(arm_api2_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(arm_api2_logic PUBLIC cxx_std_17)
set_target_properties(arm_api2_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(arm_api2_logic trajectory_msgs)
target_include_directories(arm_api2_logic PUBLIC ${EIGEN3_INCLUDE_DIR})
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(arm_api2_logic yaml-cpp::yaml-cpp)
else()
  target_link_libraries(arm_api2_logic yaml-cpp)
endif()

add_executable(
  moveit2_iface
  src/moveit2_iface.cpp
  src/moveit2_iface_config.cpp
  src/moveit2_iface_execution.cpp
  src/moveit2_iface_motion.cpp
  src/moveit2_iface_observability.cpp
  src/moveit2_iface_servo.cpp
  src/moveit2_iface_services.cpp
  src/moveit2_iface_task.cpp
  src/moveit2_iface_scene.cpp
  src/moveit2_iface_node.cpp
  src/piper_joint_gripper.cpp
  src/robotiq_gripper.cpp
  src/tcp_state_publisher.cpp
  src/utils.cpp)
target_link_libraries(moveit2_iface arm_api2_logic)
target_include_directories(moveit2_iface
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE
  include/)

# Build moveit2_iface
target_compile_features(moveit2_iface PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  moveit2_iface
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_visual_tools
  rclcpp
  rclcpp_action
  control_msgs
  trajectory_msgs
  arm_api2_msgs
  moveit_servo
  sensor_msgs
  geometry_msgs
  std_msgs
  std_srvs
  tf2_ros
  tf2_geometry_msgs
  controller_manager_msgs
  diagnostic_updater
  tf2_eigen
  geometric_shapes
)
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(moveit2_iface yaml-cpp::yaml-cpp)
else()
  target_link_libraries(moveit2_iface yaml-cpp)
endif()

# Install moveit2_iface
install(TARGETS
  moveit2_iface
  DESTINATION lib/${PROJECT_NAME})

# MoveIt Servo smoothing plugin that changes nothing (src/pass_through_smoothing.cpp):
# Servo 2.5's Butterworth filter slows the arm to 1 / (1 + c / 2) of the commanded twist.
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
add_library(arm_api2_pass_through_smoothing SHARED src/pass_through_smoothing.cpp)
target_compile_features(arm_api2_pass_through_smoothing PUBLIC cxx_std_17)
ament_target_dependencies(arm_api2_pass_through_smoothing rclcpp moveit_core pluginlib)
pluginlib_export_plugin_description_file(moveit_core smoothing_plugins.xml)
install(TARGETS arm_api2_pass_through_smoothing
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Python client: from arm_api2_py import Arm
ament_python_install_package(arm_api2_py)

# Install launch directory
install(DIRECTORY
  launch
  config
  utils
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
  PATTERN "*.txt" EXCLUDE
)

# Tutorial assets (YAML + README); pick_place_sequence.py is installed as PROGRAMS below.
install(
  DIRECTORY tutorials/
  DESTINATION share/${PROJECT_NAME}/tutorials
  FILES_MATCHING
  PATTERN "*.yaml"
  PATTERN "*.md"
  PATTERN "*.gif"
)

# Selftest assets (YAML + README); arm_api2_selftest.py is installed as PROGRAMS below.
install(
  DIRECTORY tests/arm_api2_selftest/
  DESTINATION share/${PROJECT_NAME}/tests/arm_api2_selftest
  FILES_MATCHING
  PATTERN "*.yaml"
  PATTERN "*.md"
  PATTERN "__pycache__" EXCLUDE
)

# Install C++ files
add_executable(joy_ctl src/arm_joy_node.cpp src/arm_joy.cpp)

target_include_directories(joy_ctl
  PRIVATE
  include/
)

ament_target_dependencies(joy_ctl
  rclcpp std_msgs geometry_msgs std_srvs sensor_msgs control_msgs)

install(TARGETS
joy_ctl
DESTINATION lib/${PROJECT_NAME})

add_executable(keyboard_ctl src/servo_keyboard_input.cpp)

ament_target_dependencies(keyboard_ctl
  rclcpp std_msgs geometry_msgs std_srvs sensor_msgs control_msgs rclcpp_action)

install(TARGETS
  keyboard_ctl
  DESTINATION lib/${PROJECT_NAME})

# Install Python modules
#ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  tutorials/pick_place_sequence.py
  tests/arm_api2_selftest/arm_api2_selftest.py
  examples/scripts/joint_sender_action_client_async.py
  examples/scripts/joint_sender_action_client.py
  examples/scripts/pose_sender_action_client_async.py
  examples/scripts/pose_sender_action_client.py
  examples/scripts/trajectory_sender_action_client_async.py
  examples/scripts/trajectory_sender_action_client.py
  examples/scripts/servo_twist_sender.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_cppcheck REQUIRED)
  find_package(ament_cmake_copyright REQUIRED)
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_cppcheck()
  ament_copyright()
  ament_cpplint(
    FILTERS
      -build/header_guard
      -build/include_order
      -build/include_what_you_use
      -build/namespaces
      -readability/braces
      -readability/casting
      -readability/todo
      -runtime/explicit
      -runtime/int
      -runtime/string
      -whitespace/blank_line
      -whitespace/comments
      -whitespace/line_length
  )
  ament_flake8(CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/setup.cfg)
  ament_lint_cmake()
  ament_pep257(
    --add-ignore
      D200
      D202
      D205
      D209
      D213
      D400
      D401
      D406
      D407
      D413
      D415
  )
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_logic test/test_motion_logic.cpp)
  target_link_libraries(test_motion_logic arm_api2_logic)
  ament_add_gtest(test_task_logic test/test_task_logic.cpp)
  target_link_libraries(test_task_logic arm_api2_logic)
  ament_add_gtest(test_motion_log test/test_motion_log.cpp)
  target_link_libraries(test_motion_log arm_api2_logic)
  ament_add_gtest(test_utils test/test_utils.cpp src/utils.cpp)
  target_include_directories(test_utils PRIVATE include)
  ament_target_dependencies(test_utils moveit_ros_planning_interface geometry_msgs std_msgs
    tf2 tf2_geometry_msgs)

  ament_add_pytest_test(arm_api2_py_unit tests/test_arm_api2_py.py)
  ament_add_pytest_test(
    arm_api2_selftest_unit
    tests/test_arm_api2_selftest.py
    TIMEOUT 30
  )
  ament_uncrustify()
  ament_xmllint()
endif()

ament_package()
