#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>
#include <vector>

namespace engineer_mtc::pick
{
struct Settings
{
  MotionSettings motion;
  Eigen::Isometry3d object_to_tcp; // URDF energy_link 到抓取 TCP 的变换。
  Eigen::Vector3d approach_axis;
  double pregrasp_distance;
  unsigned int max_ik_solutions;
  unsigned int max_task_solutions;
  Eigen::Vector3d extraction_axis; // URDF energy_link 中的拔矿方向。
  double extraction_distance;
  std::string object_id;
  std::vector<std::string> touch_links;
};

/// 组装预抓取阶段 1，并登记对应业务容器。
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets,
                             const collision_detection::AllowedCollisionMatrix &baseline);
/// 从预抓取候选末态组装抓取、拔离阶段 2～3。
BuiltTask createPickTailTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets,
                             const planning_scene::PlanningSceneConstPtr &start_scene);
} // namespace engineer_mtc::pick
