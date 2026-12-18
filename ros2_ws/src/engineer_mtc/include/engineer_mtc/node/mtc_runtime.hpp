#pragma once
#include "engineer_mtc/shared/task_session.hpp"
#include "engineer_mtc/shared/energy_scene.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include "engineer_mtc/shared/execution_plan.hpp"
#include <atomic>
#include <engineer_msg/msg/vision_frame.hpp>
#include <engineer_msg/msg/vision_status.hpp>
#include <engineer_msg/srv/target_lock.hpp>
#include <chrono>
#include <engineer_msg/msg/task_status.hpp>
#include <engineer_msg/msg/recovery_status.hpp>
#include <engineer_msg/msg/pick_diagnostics.hpp>
#include <engineer_msg/msg/execution_diagnostics.hpp>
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
  Place,
  Exchange
};

/// 内部共享数据与资源；锁的归属和使用范围沿用原节点
struct MtcRuntime
{
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::TaskStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  // 规划配置与输入缓存
  RobotSettings robot_;
  double max_joint_age_;
  double start_tolerance_;
  std::string execution_mode_;
  bool automatic_ = false;
  double target_wait_timeout_ = 5.;
  using Lock = engineer_msg::srv::TargetLock;
  using Frame = engineer_msg::msg::VisionFrame;
  using VisionStatus = engineer_msg::msg::VisionStatus;
  rclcpp::Client<Lock>::SharedPtr lock_[2], unlock_[2];
  rclcpp::Subscription<VisionStatus>::SharedPtr supervisor_sub_;
  std::atomic<bool> supervised_{false};
  std::atomic<uint8_t> ready_mode_{0};
  std::atomic<bool> owned_{false};
  std::mutex input_mutex_, state_mutex_, goal_mutex_, scene_mutex_;
  Status status_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr manual_;
  sensor_msgs::msg::JointState::ConstSharedPtr joints_;
  engineer_msg::msg::HardwareStatus::ConstSharedPtr hardware_;
  double hardware_timeout_ = .1;
  std::chrono::steady_clock::time_point hardware_received_{};

  // 任务共享信号与跨任务场景状态
  TaskSession session;
  bool contact_state_needs_review_ = false;
  std::atomic<bool> execution_unconfirmed_{false};
  bool preview_visible_ = false;
  std::chrono::steady_clock::time_point last_preview_update_{};

  // 场景、TF 和 ROS 通信对象；成员顺序沿用原节点，以保留资源销毁顺序。
  std::unique_ptr<EnergyScene> energy_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp_action::Client<Execute>::SharedPtr execute_client_;
  GoalHandle::SharedPtr active_goal_;
  rclcpp::Subscription<Frame>::SharedPtr vision_sub_, exchange_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr manual_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<engineer_msg::msg::HardwareStatus>::SharedPtr hardware_sub_;
  rclcpp::Service<Trigger>::SharedPtr plan_service_, manual_service_, place_service_,
      start_service_, execute_service_, next_service_, cancel_service_, replay_service_, recover_service_;
  rclcpp::Publisher<engineer_msg::msg::RecoveryStatus>::SharedPtr recovery_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr object_pub_, grasp_pub_,
      pregrasp_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr preview_pub_, layout_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Publisher<engineer_msg::msg::ExecutionDiagnostics>::SharedPtr execution_pub_;
  rclcpp::Publisher<engineer_msg::msg::PickDiagnostics>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr stage_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_pub_;
  rclcpp::TimerBase::SharedPtr preview_timer_;
};
} // namespace engineer_mtc
