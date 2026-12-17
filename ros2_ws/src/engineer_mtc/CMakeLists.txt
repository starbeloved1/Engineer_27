cmake_minimum_required(VERSION 3.8)
project(engineer_mtc)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(engineer_msg REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(urdf REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_library(grasp_geometry src/shared/grasp_geometry.cpp)
target_include_directories(grasp_geometry PUBLIC include)
target_link_libraries(grasp_geometry PUBLIC Eigen3::Eigen)
ament_target_dependencies(grasp_geometry PUBLIC geometry_msgs)
add_library(engineer_mtc_core STATIC
  src/node/mtc_node.cpp
  src/node/task_manager.cpp
  src/multi_pick/workflow.cpp
  src/multi_pick/plan_queue.cpp
  src/shared/vision_target_buffer.cpp
  src/pick/planner.cpp
  src/pick/grasp_candidates.cpp
  src/pick/execution.cpp
  src/pick/task.cpp
  src/place/planner.cpp
  src/place/execution.cpp
  src/place/task.cpp
  src/exchange/planner.cpp
  src/exchange/execution.cpp
  src/exchange/task.cpp
  src/shared/motion_stages.cpp
  src/node/task_executor.cpp
  src/shared/energy_scene.cpp
  src/node/target_processor.cpp
  src/node/task_planner.cpp
  src/shared/mtc_solver.cpp
  src/node/mtc_feedback.cpp
)
target_include_directories(engineer_mtc_core PUBLIC include)
ament_target_dependencies(engineer_mtc_core PUBLIC rclcpp geometry_msgs vision_msgs visualization_msgs sensor_msgs std_srvs moveit_msgs
  moveit_core moveit_task_constructor_msgs moveit_task_constructor_core tf2_ros tf2_eigen std_msgs rclcpp_action
  moveit_ros_planning moveit_ros_planning_interface urdf ament_index_cpp engineer_msg)
target_link_libraries(engineer_mtc_core PUBLIC grasp_geometry)
add_executable(engineer_mtc_node src/main.cpp)
target_link_libraries(engineer_mtc_node engineer_mtc_core)
install(TARGETS engineer_mtc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pick_search test/pick_search.cpp)
  target_link_libraries(test_pick_search engineer_mtc_core)
endif()
ament_package()

# Offline only. No move_group, action server, controller or hardware driver.
add_executable(pick_benchmark src/benchmark.cpp)
target_link_libraries(pick_benchmark engineer_mtc_core)
install(TARGETS pick_benchmark DESTINATION lib/${PROJECT_NAME})
