#pragma once
#include "engineer_mtc/shared/energy_scene.hpp"
#include "engineer_mtc/shared/task_settings.hpp"
#include "engineer_mtc/shared/vision_target_buffer.hpp"
#include "engineer_mtc/shared/execution_plan.hpp"
#include <atomic>
#include <chrono>
#include <engineer_msg/msg/pick_status.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_task_constructor_msgs/action/execute_task_solution.hpp>
#include <mutex>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <engineer_msg/msg/hardware_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <thread>
#include <visualization_msgs/msg/marker_array.hpp>

namespace engineer_mtc
{
enum class PlanRequest
{
  Vision,
  Manual,
  Place
};

/// 内部共享数据与资源；锁的归属和使用范围沿用原节点
struct MtcRuntime
{
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::PickStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  // 规划配置与输入缓存
  TaskSettings settings_;
  Eigen::Isometry3d object_to_tcp_;
  double max_target_age_, max_joint_age_, target_average_max_age_;
  int target_index_, target_average_samples_;
  VisionTargetBuffer vision_history_;
  std::string execution_mode_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> cancel_requested_{false};
  std::atomic<bool> owned_{false};
  std::mutex input_mutex_, state_mutex_, goal_mutex_, scene_mutex_, command_mutex_;
  Status status_;
  geometry_msgs::msg::PoseArray::ConstSharedPtr vision_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr manual_;
  sensor_msgs::msg::JointState::ConstSharedPtr joints_;
  engineer_msg::msg::HardwareStatus::ConstSharedPtr hardware_;
  double hardware_timeout_ = .1;
  std::chrono::steady_clock::time_point hardware_received_{};

  // 任务解与执行状态
  std::mutex planning_mutex_;
  moveit::task_constructor::Task *active_planning_task_ = nullptr;
  std::unique_ptr<ExecutionPlan> current_plan_;
  bool contact_state_needs_review_ = false;
  bool execution_unconfirmed_ = false;
  std::atomic<bool> plan_valid_{false};
  bool preview_visible_ = false;
  std::chrono::steady_clock::time_point last_preview_update_{};
  std::thread worker_;

  // 场景、TF 和 ROS 通信对象；成员顺序沿用原节点，以保留资源销毁顺序。
  std::unique_ptr<EnergyScene> energy_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp_action::Client<Execute>::SharedPtr execute_client_;
  GoalHandle::SharedPtr active_goal_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr vision_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr manual_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<engineer_msg::msg::HardwareStatus>::SharedPtr hardware_sub_;
  rclcpp::Service<Trigger>::SharedPtr plan_service_, manual_service_, place_service_,
      execute_service_, next_service_, cancel_service_, replay_service_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr object_pub_, grasp_pub_,
      pregrasp_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr preview_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr stage_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_pub_;
  rclcpp::TimerBase::SharedPtr preview_timer_;
};
} // namespace engineer_mtc
