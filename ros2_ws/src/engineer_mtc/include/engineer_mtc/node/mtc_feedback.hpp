#pragma once
#include <engineer_msg/msg/mineral_layout.hpp>
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{

/// 状态、目标、轨迹与标记发布
class MtcFeedback
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::TaskStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  MtcFeedback(rclcpp::Node &node, MtcRuntime &runtime) : node_(node), runtime_(runtime) {}

  /// 更新状态并发布；取消时同时清除目标标记。
  void setStatus(uint8_t phase, uint8_t stage, const std::string &detail);
  void publishStatus();
  void clearLayout();
  void publishLayout(const engineer_msg::msg::MineralLayout &layout);
  void publishTargets(const GraspTargets &targets, const builtin_interfaces::msg::Time &stamp);
  void publishPreview(const Eigen::Isometry3d &start, const Eigen::Isometry3d &end, TaskKind kind);
  void publishObjectTarget(const geometry_msgs::msg::PoseStamped &target);
  void clearPreview();
  void publishTrajectory(const moveit_msgs::msg::DisplayTrajectory &trajectory);

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
};
} // namespace engineer_mtc
