#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/shared/task_session.hpp"

namespace engineer_mtc
{
class MtcSolver
{
public:
  explicit MtcSolver(TaskSession &session) : session_(session) {}
  /// 规划共用求解：登记活动任务，支持取消，并在退出时清除登记。
  bool solve(moveit::task_constructor::Task &task, size_t count);
  /// 将候选解序列化并校验；非法候选通过 rejected 返回原因。
  static bool serializeExecutable(const moveit::task_constructor::SolutionBase &solution,
                                  moveit_task_constructor_msgs::msg::Solution &message,
                                  std::string &rejected);
  /// 将选中解整理为业务阶段，保留现有场景差分与 ACM 处理规则。
  static void appendExecutionStages(ExecutionPlan &plan, const BuiltTask &task,
                                    const moveit::task_constructor::SolutionBase &selected);
  static void appendPreview(ExecutionPlan &plan,
                            const moveit_task_constructor_msgs::msg::Solution &solution);

private:
  TaskSession &session_;
};
} // namespace engineer_mtc
