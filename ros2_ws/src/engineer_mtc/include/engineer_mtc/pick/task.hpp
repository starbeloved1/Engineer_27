#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/task_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>

namespace engineer_mtc::pick
{
/// 组装预抓取阶段 1，并登记对应业务容器。
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const TaskSettings &settings,
                             const GraspTargets &targets,
                             const collision_detection::AllowedCollisionMatrix &baseline);
/// 从预抓取候选末态组装抓取、拔离阶段 2～3。
BuiltTask createPickTailTask(const rclcpp::Node::SharedPtr &node, const TaskSettings &settings,
                             const GraspTargets &targets,
                             const planning_scene::PlanningSceneConstPtr &start_scene);
} // namespace engineer_mtc::pick
