#pragma once
#include <moveit_task_constructor_msgs/msg/solution.hpp>
#include <array>
#include <cstdint>
#include <numeric>

namespace engineer_mtc::pick
{
// Nanoseconds in execution order: open, pregrasp, approach, close, extract.
using PickTimes = std::array<int64_t, 5>;

inline PickTimes trajectoryTimes(const moveit_task_constructor_msgs::msg::Solution &main,
                                 const moveit_task_constructor_msgs::msg::Solution &tail)
{
  PickTimes times{};
  bool closed = false;
  for (const auto *solution : {&main, &tail})
    for (const auto &segment : solution->sub_trajectory)
    {
      const auto &t = segment.trajectory.joint_trajectory;
      if (t.points.empty()) continue;
      const bool grip = t.joint_names.size() == 1 && t.joint_names.front() == "gripper_state_joint";
      const auto index = solution == &main ? (grip ? 0 : 1) : (grip ? 3 : closed ? 4 : 2);
      const auto &stamp = t.points.back().time_from_start;
      times[index] += static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
      if (solution == &tail && grip) closed = true;
    }
  return times;
}

inline PickTimes executionTimes(PickTimes times, bool parallel_open, int64_t close_ns)
{
  if (parallel_open) times[0] = 0;
  if (close_ns > 0) times[3] = close_ns;
  return times;
}

inline int64_t durationNs(const PickTimes &times)
{
  return std::accumulate(times.begin(), times.end(), int64_t{0});
}
} // namespace engineer_mtc::pick
