#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/task_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>

namespace engineer_mtc::place
{
/// 从当前持矿状态组装存矿阶段 1～3，并登记对应业务容器。
BuiltTask createPlaceTask(const rclcpp::Node::SharedPtr &node, const TaskSettings &settings,
                          const Eigen::Isometry3d &storage_tip,
                          const collision_detection::AllowedCollisionMatrix &baseline);
} // namespace engineer_mtc::place
