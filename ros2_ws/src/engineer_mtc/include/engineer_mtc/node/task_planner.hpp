#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;
class TargetProcessor;

/// 按任务类型分发规划，返回完整候选计划
class TaskPlanner
{
public:
  TaskPlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
              TargetProcessor &target)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target)
  {
  }

  /// 保留取矿候选与尾段总代价选解，以及存车规划流程。
  ExecutionPlan plan(PlanRequest request, const geometry_msgs::msg::PoseStamped *fixed = nullptr);

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
};
} // namespace engineer_mtc
