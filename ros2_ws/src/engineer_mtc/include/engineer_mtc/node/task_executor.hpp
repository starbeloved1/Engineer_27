#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;

/// 硬件及关节反馈、分阶段执行与取消
class TaskExecutor
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::PickStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  TaskExecutor(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback)
      : node_(node), runtime_(runtime), feedback_(feedback)
  {
  }

  void updateJoints(sensor_msgs::msg::JointState::ConstSharedPtr message);
  void updateHardware(engineer_msg::msg::HardwareStatus::ConstSharedPtr message);
  /// 纯规划和重播不要求硬件控制权。
  bool executionNeedsHardware();
  void checkHardware();
  /// 规划候选与执行起点共用的轨迹范围校验。
  static void checkTrajectoryLimits(const moveit_task_constructor_msgs::msg::Solution &solution);
  void startExecution(bool next, Trigger::Response &response);
  void cancel(Trigger::Response &response);

private:
  void runExecution();
  void checkStart(const moveit_task_constructor_msgs::msg::Solution &solution);
  bool gripperAt(bool closed);
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
};
} // namespace engineer_mtc
