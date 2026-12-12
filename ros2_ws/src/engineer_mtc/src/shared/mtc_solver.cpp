#include "engineer_mtc/shared/mtc_solver.hpp"
#include "engineer_mtc/shared/trajectory_limits.hpp"
#include <moveit/task_constructor/storage.h>
#include <algorithm>
#include <functional>
#include <stdexcept>
#include <unordered_set>

namespace engineer_mtc
{
bool MtcSolver::solve(moveit::task_constructor::Task &task, size_t count)
{
  {
    std::lock_guard<std::mutex> lock(session_.planning_mutex);
    if (session_.cancel_requested)
      throw std::runtime_error("规划已取消");
    session_.active_planning_task = &task;
  }
  struct ClearActive
  {
    TaskSession &session_;
    ~ClearActive()
    {
      std::lock_guard<std::mutex> lock(session_.planning_mutex);
      session_.active_planning_task = nullptr;
    }
  } clear{session_};
  const auto result = task.plan(count);
  if (session_.cancel_requested)
    throw std::runtime_error("规划已取消");
  return static_cast<bool>(result);
}

bool MtcSolver::serializeExecutable(const moveit::task_constructor::SolutionBase &solution,
                                    moveit_task_constructor_msgs::msg::Solution &message,
                                    std::string &rejected)
{
  solution.toMsg(message);
  try
  {
    checkTrajectoryLimits(message);
  }
  catch (const std::runtime_error &error)
  {
    rejected = error.what();
    return false;
  }
  return true;
}
void MtcSolver::appendExecutionStages(ExecutionPlan &plan, const BuiltTask &task,
                                      const moveit::task_constructor::SolutionBase &selected)
{
  if (task.stages.empty())
    throw std::runtime_error("任务未登记业务阶段");
  std::unordered_set<const moveit::task_constructor::Stage *> registered;
  for (const auto &binding : task.stages)
    if (!binding.stage || !registered.insert(binding.stage).second)
      throw std::runtime_error("业务阶段登记为空或重复");
  std::vector<ExecutionStage> stages(task.stages.size());
  std::vector<bool> found(task.stages.size(), false);
  std::function<void(const moveit::task_constructor::SolutionBase &)> visit;
  visit = [&](const auto &solution)
  {
    const auto binding =
        std::find_if(task.stages.begin(), task.stages.end(),
                     [&](const auto &entry) { return entry.stage == solution.creator(); });
    if (binding != task.stages.end())
    {
      const size_t i = std::distance(task.stages.begin(), binding);
      if (found[i])
        throw std::runtime_error("业务阶段解重复");
      auto &stage = stages[i];
      stage.name = binding->stage->name();
      stage.contact_sensitive = binding->contact_sensitive;
      solution.toMsg(stage.solution);
      if (stage.solution.sub_trajectory.empty())
        throw std::runtime_error("业务阶段解为空");
      for (auto &segment : stage.solution.sub_trajectory)
      {
        // 仅应用差分，避免旧完整场景覆盖规划后新加入的障碍物。
        if (!segment.scene_diff.is_diff)
        {
          moveit_msgs::msg::PlanningScene diff;
          diff.is_diff = true;
          diff.robot_state.is_diff = true;
          diff.allowed_collision_matrix = std::move(segment.scene_diff.allowed_collision_matrix);
          segment.scene_diff = std::move(diff);
        }
      }
      found[i] = true;
      return;
    }
    if (const auto *sequence =
            dynamic_cast<const moveit::task_constructor::SolutionSequence *>(&solution))
      for (const auto *sub : sequence->solutions())
        visit(*sub);
    else if (const auto *wrapped =
                 dynamic_cast<const moveit::task_constructor::WrappedSolution *>(&solution))
      visit(*wrapped->wrapped());
  };
  visit(selected);
  for (size_t i = 0; i < found.size(); ++i)
    if (!found[i])
      throw std::runtime_error("轨迹缺少阶段 " + std::to_string(i + 1));
  for (auto &stage : stages)
    plan.stages.push_back(std::move(stage));
}

void MtcSolver::appendPreview(ExecutionPlan &plan,
                              const moveit_task_constructor_msgs::msg::Solution &solution)
{
  if (plan.preview.trajectory.empty())
    plan.preview.trajectory_start = solution.start_scene.robot_state;
  for (const auto &segment : solution.sub_trajectory)
    if (!segment.trajectory.joint_trajectory.points.empty())
      plan.preview.trajectory.push_back(segment.trajectory);
}

} // namespace engineer_mtc
