#pragma once
#include "engineer_mtc/shared/execution_policy.hpp"
#include <engineer_msg/msg/task_status.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_task_constructor_msgs/msg/solution.hpp>
#include <cstdint>
#include <memory>
#include <vector>

namespace engineer_mtc
{
enum class TaskKind : uint8_t
{
  None = engineer_msg::msg::TaskStatus::TASK_NONE,
  Pick = engineer_msg::msg::TaskStatus::TASK_PICK,
  Place = engineer_msg::msg::TaskStatus::TASK_PLACE,
  Exchange = engineer_msg::msg::TaskStatus::TASK_EXCHANGE
};

/// 构建时登记业务容器，直接匹配解的 creator，不依赖名称。
struct StageBinding
{
  const moveit::task_constructor::Stage *stage;
  bool contact_sensitive = false;
};
struct BuiltTask
{
  std::unique_ptr<moveit::task_constructor::Task> task;
  std::vector<StageBinding> stages;
};
struct ExecutionStage
{
  std::string name;
  moveit_task_constructor_msgs::msg::Solution solution;
  bool contact_sensitive = false;
};
struct ExecutionPlan
{
  TaskKind kind = TaskKind::None;
  uint8_t required_mode = 2;
  // Task 必须覆盖其解、阶段引用和策略的使用期；销毁时最后释放。
  std::vector<std::unique_ptr<moveit::task_constructor::Task>> tasks;
  std::vector<ExecutionStage> stages;
  std::unique_ptr<ExecutionPolicy> policy;
  moveit_msgs::msg::DisplayTrajectory preview;
  uint32_t plan_attempt = 1;
  size_t next_stage = 0;
};

} // namespace engineer_mtc
