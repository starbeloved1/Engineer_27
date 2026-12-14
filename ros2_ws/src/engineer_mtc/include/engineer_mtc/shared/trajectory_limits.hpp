#pragma once
#include <moveit_task_constructor_msgs/msg/solution.hpp>
#include <cmath>
#include <stdexcept>

namespace engineer_mtc
{
/// 候选解筛选和实际执行共用同一套轨迹范围校验。
inline void checkTrajectoryLimits(const moveit_task_constructor_msgs::msg::Solution &solution)
{
  // 检查每个轨迹点，continuous 关节也须符合串口协议的 ±180° 范围。
  constexpr double pi = 3.14159265358979323846;
  for (const auto &segment : solution.sub_trajectory)
  {
    const auto &trajectory = segment.trajectory.joint_trajectory;
    for (const auto &point : trajectory.points)
    {
      if (point.positions.size() != trajectory.joint_names.size())
        throw std::runtime_error("关节轨迹位置数量不匹配");
      for (size_t i = 0; i < point.positions.size(); ++i)
      {
        const double q = point.positions[i];
        const bool gripper = trajectory.joint_names[i] == "gripper_state_joint";
        if (!std::isfinite(q) ||
            (gripper ? (q < -1e-10 || q > .01 + 1e-10) : std::abs(q) > pi + 1e-10))
          throw std::runtime_error("轨迹超出串口位置范围: " + trajectory.joint_names[i] +
                                   " value=" + std::to_string(q) + (gripper ? " m" : " rad") +
                                   " stage_id=" + std::to_string(segment.info.stage_id));
      }
    }
  }
}
} // namespace engineer_mtc
