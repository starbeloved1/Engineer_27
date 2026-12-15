#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>
#include <vector>
#include <functional>

namespace engineer_mtc::pick
{
struct Settings
{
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
  planning_scene::PlanningSceneConstPtr failure_scene;
  moveit::core::RobotStatePtr failure_state;
  Eigen::Isometry3d failure_tip_target = Eigen::Isometry3d::Identity();
  Eigen::Vector3d failure_offset = Eigen::Vector3d::Zero();
  std::string failure_link, failure_phase;
};
// 只在整次规划无解后复核一个失败点，结果仅作诊断，不提供执行候选。
std::string diagnoseIkFailure(const TailReport &, const Settings &, const std::function<bool()> &);
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const planning_scene::PlanningSceneConstPtr &initial,
                             const moveit::core::RobotState &goal);
BuiltTask createPickTailTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets,
                             const planning_scene::PlanningSceneConstPtr &start_scene,
                             const std::shared_ptr<TailReport> &report);
} // namespace engineer_mtc::pick
