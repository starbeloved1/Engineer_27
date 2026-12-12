#pragma once
#include "engineer_mtc/exchange/task.hpp"
#include "engineer_mtc/node/target_processor.hpp"

namespace engineer_mtc
{
class MtcSolver;
}

namespace engineer_mtc::exchange
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot);
TargetSettings readTargetSettings(rclcpp::Node &node);

class ExchangePlanner
{
public:
  ExchangePlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
                  TargetProcessor &target, MtcSolver &solver)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target), solver_(solver)
  {
  }
  ExecutionPlan plan();

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  MtcSolver &solver_;
};
} // namespace engineer_mtc::exchange
