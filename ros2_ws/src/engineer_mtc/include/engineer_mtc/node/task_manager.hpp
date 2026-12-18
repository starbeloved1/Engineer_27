#pragma once
#include <optional>
#include "engineer_mtc/multi_pick/plan_queue.hpp"
#include "engineer_mtc/multi_pick/workflow.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc
{
class MtcFeedback;
class TargetProcessor;
class TaskPlanner;
class TaskExecutor;

class TaskManager
{
public:
  using Response = MtcRuntime::Trigger::Response;
  TaskManager(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
                TargetProcessor &target, TaskPlanner &planner, TaskExecutor &executor)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target), planner_(planner),
        executor_(executor), multi_(node, runtime, feedback),
        queue_(node, runtime, feedback, target, executor)
  {
  }
  void request(PlanRequest request, bool automatic, Response &response, bool serial = false);
  void recover(Response &response);
  void publishHealth();
  void startExecution(bool next, Response &response);
  void cancel(Response &response, const std::string &reason = "用户取消任务");
  void replay(Response &response);
  void monitor();
  void monitorHardware(bool changed = false);
  void updateHardware(engineer_msg::msg::HardwareStatus::ConstSharedPtr message);
  void shutdown();

private:
  bool executionNeedsHardware();
  void planCurrentPick();
  std::string waitForExecution();
  std::string failTask(const std::exception &error);
  void runExecution();
  bool executePlan(bool last);
  void commit(ExecutionPlan result);
  // 调用者持有 command_mutex_。终态作废执行资格，但保留轨迹供 replay。
  void finish(uint8_t phase, uint8_t stage, const std::string &detail);
  uint8_t mode(uint64_t &epoch);
  void run(PlanRequest request, Response &response);
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  TaskPlanner &planner_;
  TaskExecutor &executor_;
  MultiPickWorkflow multi_;
  PlanQueue queue_;

  // 受理、提交、推进与取消串行化。耗时求解和运动期间释放锁，允许取消。
  std::mutex command_mutex_;
  std::optional<std::chrono::steady_clock::time_point> pending_start_;
  std::string pending_reason_;
  std::chrono::steady_clock::time_point expiry_notice_until_{};
  std::thread worker_;
  std::string cancel_reason_;
  std::unique_ptr<ExecutionPlan> current_plan_;
  bool plan_valid_ = false;
};
} // namespace engineer_mtc
