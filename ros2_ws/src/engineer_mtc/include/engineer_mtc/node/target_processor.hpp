#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;
class TaskExecutor;

/// 目标输入、时效检查、坐标转换和空闲场景预览
class TargetProcessor
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::PickStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  TargetProcessor(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
                  TaskExecutor &executor)
      : node_(node), runtime_(runtime), feedback_(feedback), executor_(executor)
  {
  }

  void updateVision(geometry_msgs::msg::PoseArray::ConstSharedPtr message);
  void updateManual(geometry_msgs::msg::PoseStamped::ConstSharedPtr message);
  /// 视觉样本各自按采集时间转到基座后求均值；手动目标保持单帧。
  geometry_msgs::msg::PoseStamped selectTarget(bool manual);
  Eigen::Isometry3d targetInBase(const geometry_msgs::msg::PoseStamped &target);
  void checkFreshJoints();
  void previewTarget();

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TaskExecutor &executor_;
};
} // namespace engineer_mtc
