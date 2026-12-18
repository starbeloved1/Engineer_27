#pragma once
#include <optional>
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;

/// 硬件及关节反馈、分阶段执行与取消
class TaskExecutor
{
public:
  using Status = engineer_msg::msg::TaskStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  TaskExecutor(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback)
      : node_(node), runtime_(runtime), feedback_(feedback)
  {
  }

  void updateJoints(sensor_msgs::msg::JointState::ConstSharedPtr message);
  void refreshGripper();
  void checkHardware();
  void prepareAutomatic();
  void cancelGoal();
  void confirmRecovery();

  // 每个阶段单独记录回滚信息，确认完成后丢弃。
  struct StageProgress
  {
    bool contact = false;
    std::optional<moveit_msgs::msg::AllowedCollisionMatrix> collision_baseline;
  };
  void executeStage(ExecutionPlan &plan, StageProgress &progress);
  std::string recover(ExecutionPlan &plan, const StageProgress &progress, std::string detail);
  void checkStart(const moveit_task_constructor_msgs::msg::Solution &solution);

private:
  // 只在执行线程或任务空闲且持有命令锁时访问。
  std::shared_future<GoalHandle::SharedPtr> acceptance_;
  std::shared_future<GoalHandle::WrappedResult> terminal_;
  std::optional<moveit_msgs::msg::AllowedCollisionMatrix> rollback_;
  bool gripperAt(bool closed);
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
};
} // namespace engineer_mtc
