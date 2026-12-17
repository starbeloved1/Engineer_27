#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"
#include "engineer_mtc/shared/execution_plan.hpp"
#include <cmath>

namespace engineer_mtc
{
// One message per attempted stage, including rejection, timeout and cancellation.
class ExecutionMetrics
{
  using Clock = std::chrono::steady_clock;
  Clock::time_point start_ = Clock::now();
  MtcRuntime &runtime_;

public:
  engineer_msg::msg::ExecutionDiagnostics data;

  ExecutionMetrics(MtcRuntime &runtime, const ExecutionPlan &plan, rclcpp::Time stamp)
    : runtime_(runtime)
  {
    data.header.stamp = stamp;
    data.sent_seconds = data.accepted_seconds = data.result_seconds = -1.;
    {
      std::lock_guard<std::mutex> lock(runtime.state_mutex_);
      const auto &s = runtime.status_;
      data.task_id = s.task_id;
      data.vision_token = s.vision_token;
      data.pick_index = s.pick_index;
      data.target_id = s.target_id;
      data.task_type = s.task_type;
    }
    data.plan_attempt = plan.plan_attempt;
    data.stage = plan.next_stage + 1;
    const auto &stage = plan.stages[plan.next_stage];
    data.name = stage.name;
    for (const auto &sub : stage.solution.sub_trajectory)
    {
      const auto &t = sub.trajectory.joint_trajectory;
      if (t.points.empty()) continue;
      auto &seg = data.segments.emplace_back();
      seg.joint_names = t.joint_names;
      seg.points = t.points.size();
      seg.planned_seconds = rclcpp::Duration(t.points.back().time_from_start).seconds();
      data.planned_seconds += seg.planned_seconds;
      const size_t n = t.joint_names.size();
      seg.name = stage.name;
      if (plan.kind == TaskKind::Pick)
        seg.name = n == 1 ? (data.stage == 1 ? "open" : "close") :
                   (data.stage == 1 ? "pregrasp" : data.stage == 2 ? "approach" : "extract");
      seg.travel.resize(n);
      seg.peak_velocity.assign(n, -1.);
      seg.peak_acceleration.assign(n, -1.);
      for (size_t i = 0; i < t.points.size(); ++i)
      {
        const auto &pt = t.points[i];
        for (size_t j = 0; j < n; ++j)
        {
          if (i && j < pt.positions.size() && j < t.points[i-1].positions.size())
            seg.travel[j] += std::abs(pt.positions[j] - t.points[i-1].positions[j]);
          if (j < pt.velocities.size())
            seg.peak_velocity[j] = std::max(seg.peak_velocity[j], std::abs(pt.velocities[j]));
          if (j < pt.accelerations.size())
            seg.peak_acceleration[j] = std::max(seg.peak_acceleration[j], std::abs(pt.accelerations[j]));
        }
      }
    }
  }

  double elapsed() const { return std::chrono::duration<double>(Clock::now() - start_).count(); }

  ~ExecutionMetrics() noexcept
  {
    data.elapsed_seconds = elapsed();
    try { runtime_.execution_pub_->publish(data); }
    catch (...) {} // ROS shutdown must not mask the execution result.
  }
};
} // namespace engineer_mtc
