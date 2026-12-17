#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>
#include <vector>

namespace engineer_mtc::pick
{
struct Scaling
{
  double velocity, acceleration;
};

struct Settings
{
  bool time_priority = true;
  bool parallel_open = true;
  int64_t close_ns = 300000000;
  Scaling pregrasp, approach, extract, gripper;
  double first_timeout, improvement;
  unsigned minimum, stagnation;
  bool early_stop, details;
  MotionSettings motion;
  Eigen::Isometry3d object_to_tcp; // URDF energy_link 到抓取 TCP 的变换。
  Eigen::Vector3d approach_axis;
  double pregrasp_distance;
  unsigned int max_ik_solutions;
  unsigned int paths_per_ik, max_pick_candidates;
  double half_angle, angle_step, total_timeout, jump_threshold, max_joint_step_deg;
  Eigen::Vector3d extraction_axis; // URDF energy_link 中的拔矿方向。
  double extraction_distance;
  std::string object_id;
  std::vector<std::string> touch_links;
};

struct TailReport
{
  bool approached = false;
  double max_step_deg = 0;
  std::string failure;
};
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const planning_scene::PlanningSceneConstPtr &initial,
                             const moveit::core::RobotState &goal);
BuiltTask createPickTailTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets,
                             const planning_scene::PlanningSceneConstPtr &start_scene,
                             const std::shared_ptr<TailReport> &report);
} // namespace engineer_mtc::pick
