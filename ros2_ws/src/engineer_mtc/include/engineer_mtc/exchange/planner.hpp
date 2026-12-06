#pragma once
#include "engineer_mtc/exchange/task.hpp"
#include "engineer_mtc/node/target_processor.hpp"

namespace engineer_mtc
{
class TaskPlanner;
}

namespace engineer_mtc::exchange
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot);
TargetSettings readTargetSettings(rclcpp::Node &node);

class ExchangePlanner
{
public:
  ExchangePlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
                  TargetProcessor &target, TaskPlanner &common)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target), common_(common)
  {
  }
  ExecutionPlan plan();

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  TaskPlanner &common_;
};
} // namespace engineer_mtc::exchange
