#pragma once
#include "engineer_mtc/pick/planner.hpp"
#include <engineer_msg/msg/pick_queue_status.hpp>
#include <condition_variable>

namespace engineer_mtc
{
class TaskExecutor;
// One serial planner. Only take() may promote a solution into the live scene.
class PlanQueue
{
  using Queue = engineer_msg::msg::PickQueueStatus;
  using Slot = engineer_msg::msg::PickPlanStatus;
  using D = pick::Diagnostics;
  using Clock = std::chrono::steady_clock;

public:
  PlanQueue(rclcpp::Node &, MtcRuntime &, MtcFeedback &, TargetProcessor &, TaskExecutor &);
  ~PlanQueue();
  void begin(const engineer_msg::msg::MineralLayout &, const std::vector<int64_t> &);
  ExecutionPlan take(size_t index, const geometry_msgs::msg::PoseStamped &pose);
  void executing(size_t index);
  void completed(size_t index);
  void finish(uint8_t phase, const std::string &detail);

private:
  void publishLocked(bool force = true);
  void stop();
  void forecast(size_t index);
  pick::PlanningResult compute(size_t index, pick::PlanningInput input, uint8_t source);
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  TaskExecutor &executor_;
  bool enabled_;
  rclcpp::Publisher<Queue>::SharedPtr publisher_;
  Clock::time_point last_{};
  std::array<sensor_msgs::msg::JointState, 2> starts_;
  std::array<moveit_msgs::msg::CollisionObject, 3> objects_;
  std::shared_ptr<const pick::Scene> baseline_;
  pick::Settings settings_;
  std::thread worker_;
  std::atomic<bool> abort_{false};
  std::mutex mutex_;
  std::condition_variable changed_;
  Queue status_;
  std::array<std::optional<pick::PlanningResult>, 3> results_;
};
} // namespace engineer_mtc
