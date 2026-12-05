#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include <rclcpp/rclcpp.hpp>

namespace engineer_mtc
{
struct MtcRuntime;
class MtcFeedback;
class TargetProcessor;
class TaskPlanner;
} // namespace engineer_mtc

namespace engineer_mtc::pick
{
class PickPlanner
{
public:
  PickPlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
              TargetProcessor &target, TaskPlanner &common)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target), common_(common)
  {
  }
  ExecutionPlan plan(bool manual);

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  TaskPlanner &common_;
};
} // namespace engineer_mtc::pick
