#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>
#include <vector>

namespace engineer_mtc::place
{
struct Settings
{
  MotionSettings motion;
  Eigen::Isometry3d storage_pose;
  Eigen::Vector3d approach_axis;
  Eigen::Vector3d storage_axis;
  double storage_distance;
  double retreat_distance;
  unsigned int max_ik_solutions;
  unsigned int max_task_solutions;
  std::string object_id;
  std::vector<std::string> touch_links;
  std::vector<std::string> storage_contact_objects;
};

/// 从当前持矿状态组装存矿阶段 1～3，并登记对应业务容器。
BuiltTask createPlaceTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                          const Eigen::Isometry3d &storage_tip,
                          const collision_detection::AllowedCollisionMatrix &baseline);
} // namespace engineer_mtc::place
