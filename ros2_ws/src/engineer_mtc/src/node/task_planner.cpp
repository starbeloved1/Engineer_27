#include "engineer_mtc/node/task_planner.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include "engineer_mtc/pick/planner.hpp"
#include "engineer_mtc/place/planner.hpp"
#include "engineer_mtc/exchange/planner.hpp"
#include <moveit/task_constructor/storage.h>
#include <algorithm>
#include <functional>
#include <stdexcept>
#include <unordered_set>

namespace engineer_mtc
{
void TaskPlanner::plan(PlanRequest request, Trigger::Response &response)
{
  // 检查
  const bool is_place = request == PlanRequest::Place;
  const bool is_exchange = request == PlanRequest::Exchange;
  const auto kind = is_exchange ? TaskKind::Exchange : is_place ? TaskKind::Place : TaskKind::Pick;
  const std::string task_name = is_exchange ? "兑矿抓柱" : is_place ? "持矿存车" : "外部取矿";
  std::unique_lock<std::mutex> command(runtime_.command_mutex_);
  if (runtime_.busy_.exchange(true))
  {
    response.message = "任务忙，本次请求不排队";
    return;
  }
  struct Release
  {
    std::atomic<bool> &flag;
    ~Release()
    {
      flag = false;
    }
  } release{runtime_.busy_};
  if (runtime_.execution_unconfirmed_)
  {
    response.message = "旧轨迹是否停止或碰撞许可是否恢复尚未确认，请检查控制器和规划场景";
    return;
  }
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    if (runtime_.status_.phase == Status::WAITING_NEXT)
    {
      response.message = "调试任务未结束，请继续或取消";
      return;
    }
  }
  runtime_.plan_valid_ = false;
  runtime_.cancel_requested_ = false;
  if (runtime_.worker_.joinable())
    runtime_.worker_.join();
  runtime_.current_plan_.reset();
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    ++runtime_.status_.task_id;
    runtime_.status_.task_type = static_cast<uint8_t>(kind);
  }
  feedback_.setStatus(Status::PLANNING, 0, "规划" + task_name);
  command.unlock();
  feedback_.publishTrajectory(moveit_msgs::msg::DisplayTrajectory{});
  feedback_.clearPreview();
  try
  {
    auto result =
        is_exchange ? exchange::ExchangePlanner(node_, runtime_, feedback_, target_, *this).plan()
        : is_place  ? place::PlacePlanner(node_, runtime_, feedback_, target_, *this).plan()
                    : pick::PickPlanner(node_, runtime_, feedback_, target_, *this)
                         .plan(request == PlanRequest::Manual);
    std::lock_guard<std::mutex> commit(runtime_.command_mutex_);
    if (runtime_.cancel_requested_)
      throw std::runtime_error("规划已取消");
    if (result.preview.trajectory.empty())
      throw std::runtime_error("完整解没有运动轨迹");
    runtime_.current_plan_ = std::make_unique<ExecutionPlan>(std::move(result));
    runtime_.required_mode_ = runtime_.current_plan_->required_mode;
    feedback_.publishTrajectory(runtime_.current_plan_->preview);
    runtime_.plan_valid_ = true;
    response.success = true;
    response.message = task_name + "已规划，调用 execute 开始运动";
    feedback_.setStatus(Status::READY, 0, response.message);
  }
  catch (const std::exception &error)
  {
    runtime_.owned_ = runtime_.contact_state_needs_review_ || runtime_.energy_->attached();
    response.message = error.what();
    feedback_.setStatus(runtime_.cancel_requested_ ? Status::CANCELED : Status::FAILED, 0,
                        response.message);
  }
}

void TaskPlanner::replay(Trigger::Response &response)
{
  std::lock_guard<std::mutex> lock(runtime_.command_mutex_);
  if (runtime_.busy_ ||
      (!runtime_.current_plan_ || runtime_.current_plan_->preview.trajectory.empty()))
  {
    response.message = "当前没有可重播的完整规划";
    return;
  }
  feedback_.publishTrajectory(runtime_.current_plan_->preview);
  response.success = true;
  response.message = "已重播完整规划（仅动画预览）";
}

bool TaskPlanner::solve(moveit::task_constructor::Task &task, size_t count)
{
  auto &runtime = runtime_;
  {
    std::lock_guard<std::mutex> lock(runtime.planning_mutex_);
    if (runtime.cancel_requested_)
      throw std::runtime_error("规划已取消");
    runtime.active_planning_task_ = &task;
  }
  struct ClearActive
  {
    MtcRuntime &runtime;
    ~ClearActive()
    {
      std::lock_guard<std::mutex> lock(runtime.planning_mutex_);
      runtime.active_planning_task_ = nullptr;
    }
  } clear{runtime};
  const auto result = task.plan(count);
  if (runtime.cancel_requested_)
    throw std::runtime_error("规划已取消");
  return static_cast<bool>(result);
}

bool TaskPlanner::serializeExecutable(const moveit::task_constructor::SolutionBase &solution,
                                      moveit_task_constructor_msgs::msg::Solution &message,
                                      std::string &rejected)
{
  solution.toMsg(message);
  try
  {
    TaskExecutor::checkTrajectoryLimits(message);
  }
  catch (const std::runtime_error &error)
  {
    rejected = error.what();
    return false;
  }
  return true;
}
void TaskPlanner::appendExecutionStages(ExecutionPlan &plan, const BuiltTask &task,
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
    const auto binding = std::find_if(task.stages.begin(), task.stages.end(),
                                      [&](const auto &entry)
                                      {
                                        return entry.stage == solution.creator();
                                      });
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

void TaskPlanner::appendPreview(ExecutionPlan &plan,
                                const moveit_task_constructor_msgs::msg::Solution &solution)
{
  if (plan.preview.trajectory.empty())
    plan.preview.trajectory_start = solution.start_scene.robot_state;
  for (const auto &segment : solution.sub_trajectory)
    if (!segment.trajectory.joint_trajectory.points.empty())
      plan.preview.trajectory.push_back(segment.trajectory);
}

} // namespace engineer_mtc
