#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;
class TargetProcessor;

/// 取矿／存车规划编排和可视化重播
class TaskPlanner
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::PickStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  TaskPlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
              TargetProcessor &target)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target)
  {
  }

  /// 保留取矿候选与尾段总代价选解，以及存车规划流程。
  void plan(PlanRequest request, Trigger::Response &response);
  void replay(Trigger::Response &response);

  /// 规划共用求解：登记活动任务，支持取消，并在退出时清除登记。
  bool solve(moveit::task_constructor::Task &task, size_t count);
  /// 将候选解序列化并校验；非法候选通过 rejected 返回原因。
  static bool serializeExecutable(const moveit::task_constructor::SolutionBase &solution,
                                  moveit_task_constructor_msgs::msg::Solution &message,
                                  std::string &rejected);
  /// 将选中解整理为业务阶段，保留现有场景差分与 ACM 处理规则。
  static void appendExecutionStages(ExecutionPlan &plan, const BuiltTask &task,
                                    const moveit::task_constructor::SolutionBase &selected);
  static void appendPreview(ExecutionPlan &plan,
                            const moveit_task_constructor_msgs::msg::Solution &solution);

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
};
} // namespace engineer_mtc
