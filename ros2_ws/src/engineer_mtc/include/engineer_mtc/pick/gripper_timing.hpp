#pragma once
#include "engineer_mtc/pick/trajectory_time.hpp"
#include <rclcpp/duration.hpp>
#include <stdexcept>

namespace engineer_mtc::pick
{
// Preserve scene-only segments and their ordering, in particular the contact
// permissions before motion and the attachment after the closed hold.
inline void applyGripperTiming(moveit_task_constructor_msgs::msg::Solution &pregrasp,
                               moveit_task_constructor_msgs::msg::Solution &grasp,
                               bool parallel_open, int64_t close_ns)
{
  constexpr auto joint = "gripper_state_joint";
  if (parallel_open)
  {
    bool arm = false;
    for (auto &segment : pregrasp.sub_trajectory)
    {
      auto &t = segment.trajectory.joint_trajectory;
      if (t.points.empty()) continue;
      if (t.joint_names.size() == 1 && t.joint_names.front() == joint)
      {
        t = trajectory_msgs::msg::JointTrajectory();
        segment.execution_info.controller_names.clear();
        continue;
      }
      if (t.joint_names.size() != 6 || arm)
        throw std::runtime_error("预抓取轨迹结构异常");
      arm = true;
      t.joint_names.emplace_back(joint);
      segment.execution_info.controller_names = {"arm_controller", "gripper_controller"};
      for (auto &p : t.points)
      {
        p.positions.push_back(.01);
        if (!p.velocities.empty()) p.velocities.push_back(0.);
        if (!p.accelerations.empty()) p.accelerations.push_back(0.);
        if (!p.effort.empty()) p.effort.push_back(0.);
      }
    }
    if (!arm) throw std::runtime_error("缺少预抓取运动");
  }
  bool closed = false;
  for (auto &segment : grasp.sub_trajectory)
  {
    auto &t = segment.trajectory.joint_trajectory;
    if (t.joint_names.size() != 1 || t.joint_names.front() != joint) continue;
    if (closed || close_ns <= 0) throw std::runtime_error("闭爪保持轨迹异常");
    closed = true;
    // Both samples command CLOSED. Interpolating from OPEN would delay the switch.
    t.points.clear();
    t.points.resize(2);
    for (auto &p : t.points)
    {
      p.positions = {0.};
      p.velocities = {0.};
      p.accelerations = {0.};
    }
    t.points.back().time_from_start = rclcpp::Duration::from_nanoseconds(close_ns);
  }
  if (!closed) throw std::runtime_error("缺少闭爪轨迹");
}
} // namespace engineer_mtc::pick
