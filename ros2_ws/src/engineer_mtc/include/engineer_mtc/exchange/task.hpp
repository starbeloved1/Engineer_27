#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"

namespace engineer_mtc::exchange
{
struct Settings
{
  MotionSettings motion;
  Eigen::Isometry3d object_to_tcp;
  Eigen::Vector3d approach_axis;
  double pregrasp_distance;
  unsigned int max_ik_solutions;
  unsigned int max_task_solutions;
};

/// Task 1 仅包含业务阶段 1：开爪并到预抓取位。
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets);
/// Task 2 从选中的预抓取末态出发，仅包含业务阶段 2：前进并闭爪。
BuiltTask createGraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                          const GraspTargets &targets,
                          const planning_scene::PlanningSceneConstPtr &start_scene);
} // namespace engineer_mtc::exchange
