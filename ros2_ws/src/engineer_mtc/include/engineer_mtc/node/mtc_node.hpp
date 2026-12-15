#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;
class TaskExecutor;
class TargetProcessor;
class TaskPlanner;
class TaskManager;

/// ROS 参数、通信注册、组件装配与生命周期。
class MtcNode : public rclcpp::Node
{
public:
  explicit MtcNode(const rclcpp::NodeOptions &options);
  ~MtcNode() override;
  void initializePlanning();
  void shutdown();

private:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::TaskStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  // runtime 最后销毁；析构函数先取消活动目标并等待执行线程结束。
  MtcRuntime runtime_;
  std::unique_ptr<MtcFeedback> feedback_;
  std::unique_ptr<TaskExecutor> executor_;
  std::unique_ptr<TargetProcessor> target_;
  std::unique_ptr<TaskPlanner> planner_;
  std::unique_ptr<TaskManager> task_manager_;
};
} // namespace engineer_mtc
