cmake_minimum_required(VERSION 3.8)
project(fr3_cooperative_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_ros_planning REQUIRED)

# --- Mevcut koordinator (degistirilmedi) ---
add_executable(dual_arm_coordinator src/dual_arm_coordinator.cpp)
target_include_directories(dual_arm_coordinator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(dual_arm_coordinator PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  dual_arm_coordinator
  "rclcpp"
  "moveit_ros_planning_interface"
  "geometry_msgs"
  "tf2_geometry_msgs"
)

# --- Asama 1: uzanma testi (kutu yok, gripper yok) ---
add_executable(dual_arm_reach_test src/dual_arm_reach_test.cpp)
target_include_directories(dual_arm_reach_test PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(dual_arm_reach_test PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  dual_arm_reach_test
  "rclcpp"
  "moveit_ros_planning_interface"
  "moveit_msgs"
  "geometry_msgs"
  "tf2_geometry_msgs"
)

# --- Shared library: world model, monitors, arm motion toolbox, left/right arm tasks ---
set(CORE_DEPENDENCIES
  rclcpp rclcpp_action control_msgs controller_manager_msgs sensor_msgs shape_msgs ros_gz_interfaces
  moveit_ros_planning_interface moveit_core moveit_msgs geometry_msgs geometric_shapes std_msgs)
add_library(fr3_cooperative_core STATIC
  src/lib/world_model.cpp
  src/lib/box_tracker.cpp
  src/lib/gripper.cpp
  src/lib/contact_monitor.cpp
  src/lib/arm_motion.cpp
  src/tasks/left_transfer.cpp
  src/tasks/right_transfer.cpp)
target_include_directories(fr3_cooperative_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(fr3_cooperative_core PUBLIC cxx_std_17)
ament_target_dependencies(fr3_cooperative_core ${CORE_DEPENDENCIES})

foreach(task_node single_arm_pick_test right_arm_table_pick transfer_task)
  add_executable(${task_node} src/${task_node}.cpp)
  target_link_libraries(${task_node} fr3_cooperative_core)
  ament_target_dependencies(${task_node} ${CORE_DEPENDENCIES})
endforeach()

# Offline tools (robot model only; no Gazebo/move_group)
add_executable(reachability_map src/tools/reachability_map.cpp)
target_link_libraries(reachability_map fr3_cooperative_core)
ament_target_dependencies(reachability_map ${CORE_DEPENDENCIES} moveit_ros_planning)

install(TARGETS dual_arm_coordinator dual_arm_reach_test single_arm_pick_test right_arm_table_pick transfer_task reachability_map
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/gripper_alignment_check.py scripts/batch_transfer_test.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Simulation hold clock (compartment-transfer-baseline): plain C++ unit test.
  add_executable(simulation_hold_clock_test test/simulation_hold_clock_test.cpp)
  target_compile_features(simulation_hold_clock_test PRIVATE cxx_std_17)
  target_include_directories(simulation_hold_clock_test PRIVATE include)
  add_test(NAME simulation_hold_clock_test COMMAND simulation_hold_clock_test)
  # Offline: incomplete fine paths are diagnosed without crashing (run via
  # launch/fine_path_diagnosis_test.launch.py, which supplies the robot model).
  add_executable(fine_path_diagnosis_test test/fine_path_diagnosis_test.cpp)
  target_link_libraries(fine_path_diagnosis_test fr3_cooperative_core)
  ament_target_dependencies(fine_path_diagnosis_test ${CORE_DEPENDENCIES} moveit_ros_planning)
  install(TARGETS fine_path_diagnosis_test DESTINATION lib/${PROJECT_NAME})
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

ament_package()
