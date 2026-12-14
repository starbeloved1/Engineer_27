#pragma once
#include <moveit/robot_state/robot_state.h>
#include "engineer_mtc/pick/task.hpp"
#include <engineer_msg/msg/pick_diagnostics.hpp>

namespace engineer_mtc::pick
{
struct Direction
{
  double degrees;
  GraspTargets targets;
  std::vector<moveit::core::RobotState> states;
};
std::vector<Direction> directions(const Settings &, const Eigen::Isometry3d &, bool multi);
bool addIk(Direction &, const moveit::core::RobotState &, const Settings &, bool randomize,
           double timeout, engineer_msg::msg::PickDiagnostics &);
void travel(const moveit::core::RobotState &, const Settings &,
            const moveit_task_constructor_msgs::msg::Solution &, engineer_msg::msg::PickCandidate &);
} // namespace engineer_mtc::pick
