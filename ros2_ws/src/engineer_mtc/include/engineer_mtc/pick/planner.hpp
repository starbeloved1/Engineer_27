#pragma once
#include "engineer_mtc/pick/trajectory_time.hpp"
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/pick/task.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include <rclcpp/rclcpp.hpp>

namespace engineer_mtc
{
struct MtcRuntime;
class MtcFeedback;
class TargetProcessor;
class MtcSolver;
} // namespace engineer_mtc

namespace engineer_mtc::pick
{
/// 启动时声明、校验；每次规划重新读取动作参数，形成当前规划的独立快照。
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot, const std::string &object_id);
/// 输入配置在节点启动时读取，用于订阅、连续取样和空闲预览。
TargetSettings readTargetSettings(rclcpp::Node &node);

using Diagnostics = engineer_msg::msg::PickDiagnostics;
using Scene = moveit_msgs::msg::PlanningScene;
struct PlanningInput
{
  Settings settings;
  std::shared_ptr<const Scene> scene;
  moveit_msgs::msg::CollisionObject energy;
  sensor_msgs::msg::JointState joints;
  Diagnostics stats;
  // Optional observation of the exact serialized pair before candidate selection.
  std::function<void(unsigned, const PickTimes &)> observe_candidate{};
};
struct PlanningResult
{
  ExecutionPlan plan;
  GraspTargets targets;
};
PlanningResult solvePick(rclcpp::Node &node, MtcSolver &solver, PlanningInput input,
                         std::function<bool()> canceled,
                         std::function<void(const Diagnostics &)> report);
PlanningInput capture(rclcpp::Node &node, MtcRuntime &runtime, TargetProcessor &target,
                      const geometry_msgs::msg::PoseStamped &pose);
ExecutionPlan adopt(MtcRuntime &runtime, MtcFeedback &feedback, PlanningResult result,
                    const builtin_interfaces::msg::Time &stamp);

class PickPlanner
{
public:
  PickPlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
              TargetProcessor &target, MtcSolver &solver)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target), solver_(solver)
  {
  }
  ExecutionPlan plan(bool manual);

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  MtcSolver &solver_;
};
} // namespace engineer_mtc::pick
