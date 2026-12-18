#include "engineer_mtc/node/task_executor.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/shared/trajectory_limits.hpp"
#include <algorithm>
#include <cmath>
#include "engineer_mtc/node/execution_metrics.hpp"
#include <map>
#include <optional>

namespace engineer_mtc
{
void TaskExecutor::updateJoints(sensor_msgs::msg::JointState::ConstSharedPtr m)
{
  bool gripper_confirmed = false;
  {
    std::lock_guard<std::mutex> l(runtime_.input_mutex_);
    runtime_.joints_ = m;
    gripper_confirmed =
        runtime_.hardware_ && runtime_.hardware_->feedback_valid && !runtime_.hardware_->faulted &&
        (runtime_.hardware_->gripper_state & 7) == 1 &&
        std::abs((node_.now() - rclcpp::Time(runtime_.hardware_->header.stamp)).seconds()) <=
            runtime_.hardware_timeout_;
  }
  const double age = (node_.now() - rclcpp::Time(m->header.stamp)).seconds();
  if (age < -.1 || age > runtime_.max_joint_age_)
    return;
  for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i)
    if (m->name[i] == "gripper_state_joint")
    {
      const double p = m->position[i];
      const bool known =
          gripper_confirmed && std::isfinite(p) && (std::abs(p) < 1e-4 || std::abs(p - .01) < 1e-4);
      bool changed;
      {
        std::lock_guard<std::mutex> l(runtime_.state_mutex_);
        const bool closed = std::abs(p) < 1e-4;
        changed = runtime_.status_.gripper_known != known ||
                  (known && runtime_.status_.gripper_closed != closed);
        runtime_.status_.gripper_known = known;
        if (known)
          runtime_.status_.gripper_closed = closed;
      }
      if (changed)
      {
        if (known)
        {
          std_msgs::msg::Bool b;
          b.data = std::abs(p) < 1e-4;
          runtime_.gripper_pub_->publish(b);
        }
        feedback_.publishStatus();
      }
    }
}

void TaskExecutor::checkHardware()
{
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  if (!runtime_.hardware_ || !runtime_.hardware_->feedback_valid || runtime_.hardware_->faulted ||
      std::chrono::duration<double>(std::chrono::steady_clock::now() - runtime_.hardware_received_)
              .count() > runtime_.hardware_timeout_ ||
      std::abs((node_.now() - rclcpp::Time(runtime_.hardware_->header.stamp)).seconds()) >
          runtime_.hardware_timeout_)
    throw std::runtime_error("硬件反馈失效或超时");
  if (runtime_.hardware_->mode != runtime_.session.required_mode.load() ||
      runtime_.hardware_->control_epoch != runtime_.session.required_epoch ||
      !runtime_.hardware_->tx_enabled || (runtime_.hardware_->gripper_state & 6))
    throw std::runtime_error("当前未取得自动控制权，或夹爪存在故障／堵转");
}

void TaskExecutor::refreshGripper()
{
  bool fresh = false;
  {
    std::lock_guard<std::mutex> l(runtime_.input_mutex_);
    if (runtime_.joints_)
    {
      const double age = (node_.now() - rclcpp::Time(runtime_.joints_->header.stamp)).seconds();
      fresh = age >= -.1 && age <= runtime_.max_joint_age_;
    }
  }
  bool stale = false;
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    stale = runtime_.status_.gripper_known && !fresh;
    if (stale)
      runtime_.status_.gripper_known = false;
  }
  if (stale)
    feedback_.publishStatus();
}

void TaskExecutor::checkStart(const moveit_task_constructor_msgs::msg::Solution &solution)
{
  checkHardware();
  checkTrajectoryLimits(solution);
  sensor_msgs::msg::JointState::ConstSharedPtr current;
  {
    std::lock_guard<std::mutex> l(runtime_.input_mutex_);
    current = runtime_.joints_;
  }
  if (!current ||
      (node_.now() - rclcpp::Time(current->header.stamp)).seconds() > runtime_.max_joint_age_)
    throw std::runtime_error("执行前关节反馈已过期");
  std::map<std::string, double> actual;
  for (size_t i = 0; i < current->name.size() && i < current->position.size(); ++i)
    actual[current->name[i]] = current->position[i];
  const auto &start = solution.start_scene.robot_state.joint_state;
  if (start.name.empty() || start.name.size() != start.position.size())
    throw std::runtime_error("阶段缺少完整起点状态");
  for (size_t i = 0; i < start.name.size(); ++i)
  {
    auto it = actual.find(start.name[i]);
    if (it == actual.end() || !std::isfinite(it->second))
      throw std::runtime_error("缺少关节反馈: " + start.name[i]);
    double delta = it->second - start.position[i];
    const bool gripper = start.name[i] == "gripper_state_joint";
    if (!gripper)
      delta = std::atan2(std::sin(delta), std::cos(delta));
    // 串口联调期间，仅对机械臂关节检查起点位置偏差。
    if (!gripper && std::abs(delta) > runtime_.start_tolerance_)
      throw std::runtime_error("实际起点偏离规划: " + start.name[i] + " 偏差=" +
                               std::to_string(std::abs(delta)) + " rad，容差=" +
                               std::to_string(runtime_.start_tolerance_) + " rad");
  }
}

bool TaskExecutor::gripperAt(bool closed)
{
  std::lock_guard<std::mutex> l(runtime_.input_mutex_);
  if (!runtime_.hardware_ || !runtime_.hardware_->feedback_valid || runtime_.hardware_->faulted ||
      (runtime_.hardware_->gripper_state & 7) != 1 ||
      std::abs((node_.now() - rclcpp::Time(runtime_.hardware_->header.stamp)).seconds()) >
          runtime_.hardware_timeout_)
    return false;
  if (!runtime_.joints_ || (node_.now() - rclcpp::Time(runtime_.joints_->header.stamp)).seconds() >
                               runtime_.max_joint_age_)
    return false;
  for (size_t i = 0; i < runtime_.joints_->name.size() && i < runtime_.joints_->position.size();
       ++i)
    if (runtime_.joints_->name[i] == "gripper_state_joint")
      return std::abs(runtime_.joints_->position[i] - (closed ? 0. : .01)) < 1e-4;
  return false;
}

void TaskExecutor::prepareAutomatic()
{
  checkHardware();
  if (!runtime_.execute_client_->wait_for_action_server(std::chrono::seconds(2)))
    throw std::runtime_error("ExecuteTaskSolution 未就绪");
}

void TaskExecutor::cancelGoal()
{
  std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
  if (runtime_.active_goal_)
    runtime_.execute_client_->async_cancel_goal(runtime_.active_goal_);
}

void TaskExecutor::executeStage(ExecutionPlan &plan, StageProgress &progress)
{
  bool stopping_timed_out = false;
  if (runtime_.session.cancel_requested || !rclcpp::ok())
    throw std::runtime_error("执行已取消");
  const auto index = plan.next_stage;
  ExecutionMetrics metrics(runtime_, plan, node_.now());
  checkStart(plan.stages[index].solution);
  feedback_.setStatus(Status::EXECUTING, index + 1, "执行本阶段，等待控制器及场景反馈");
  // 只备份实际场景，正常许可变化由阶段解内的节点执行。
  progress.collision_baseline = runtime_.energy_->collisionMatrix();
  if (runtime_.session.cancel_requested)
    throw std::runtime_error("执行已取消");
  Execute::Goal goal;
  goal.solution = plan.stages[index].solution;
  auto options = rclcpp_action::Client<Execute>::SendGoalOptions();
  std::weak_ptr<rclcpp::Node> weak = node_.shared_from_this();
  // runtime 归所属节点所有；先锁住节点，回调才可访问共享状态。
  auto *runtime = &runtime_;
  options.goal_response_callback = [weak, runtime](GoalHandle::SharedPtr handle)
  {
    if (auto node = weak.lock(); node && handle && runtime->session.cancel_requested)
      runtime->execute_client_->async_cancel_goal(handle);
  };
  metrics.data.sent_seconds = metrics.elapsed();
  acceptance_ = runtime_.execute_client_->async_send_goal(goal, options);
  const auto accept_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (acceptance_.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
    if (!rclcpp::ok() || std::chrono::steady_clock::now() > accept_deadline)
    {
      runtime_.session.cancel_requested = true;
      runtime_.execution_unconfirmed_ = true;
      throw std::runtime_error("执行服务未确认接收，需检查实际动作状态");
    }
  auto handle = acceptance_.get();
  if (handle) metrics.data.accepted_seconds = metrics.elapsed();
  if (!handle)
  {
    acceptance_ = {};
    throw std::runtime_error("执行请求被 MoveIt 拒绝");
  }
  {
    std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
    runtime_.active_goal_ = handle;
  }
  progress.contact = plan.stages[index].contact_sensitive;
  if (runtime_.session.cancel_requested)
    runtime_.execute_client_->async_cancel_goal(handle);
  double seconds = 0;
  for (const auto &segment : goal.solution.sub_trajectory)
    if (!segment.trajectory.joint_trajectory.points.empty())
    {
      const auto &t = segment.trajectory.joint_trajectory.points.back().time_from_start;
      seconds += t.sec + t.nanosec * 1e-9;
    }
  terminal_ = runtime_.execute_client_->async_get_result(handle);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds * 1.5 + 10.);
  bool cancel_sent = runtime_.session.cancel_requested;
  const auto stop_deadline = deadline + std::chrono::seconds(5);
  while (terminal_.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
  {
    if (!rclcpp::ok())
      throw std::runtime_error("ROS 正在关闭");
    if (runtime_.session.cancel_requested && !cancel_sent)
    {
      runtime_.execute_client_->async_cancel_goal(handle);
      cancel_sent = true;
    }
    const auto now_steady = std::chrono::steady_clock::now();
    if (now_steady > deadline && !stopping_timed_out)
    {
      stopping_timed_out = true;
      if (!cancel_sent)
        runtime_.execute_client_->async_cancel_goal(handle);
      cancel_sent = true;
    }
    if (now_steady > stop_deadline)
    {
      runtime_.execution_unconfirmed_ = true;
      throw std::runtime_error("控制器执行超时，尚未确认停止");
    }
  }
  const auto completed = terminal_.get();
  if (completed.code == rclcpp_action::ResultCode::UNKNOWN)
    throw std::runtime_error("执行终态未知，需核实停止状态");
  acceptance_ = {};
  terminal_ = {};
  metrics.data.result_seconds = metrics.elapsed();
  {
    std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
    runtime_.active_goal_.reset();
  }
  if (stopping_timed_out)
    throw std::runtime_error("控制器执行超时，已收到终态");
  if (runtime_.session.cancel_requested)
    throw std::runtime_error("执行已取消");
  if (completed.code != rclcpp_action::ResultCode::SUCCEEDED || !completed.result ||
      completed.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    throw std::runtime_error(
        "阶段执行失败，MoveIt code=" +
        std::to_string(completed.result ? completed.result->error_code.val : 0));
  // 重试机制共用；阶段需要确认的业务状态由任务策略决定。
  bool confirmed = false;
  for (int retry = 0; retry < 20 && rclcpp::ok() && !runtime_.session.cancel_requested; ++retry)
  {
    if (plan.policy->stageConfirmed(index))
    {
      metrics.data.confirmed = confirmed = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!confirmed)
    throw std::runtime_error("阶段反馈不符合预期：任务场景状态未确认");
  progress.contact = false;
  progress.collision_baseline.reset();
}

std::string TaskExecutor::recover(ExecutionPlan &plan, const StageProgress &progress,
                                  std::string detail)
{
  if (acceptance_.valid()) runtime_.execution_unconfirmed_ = true;
  // 收到终态后才回滚；停止未确认时不改变现场许可，继续阻止新任务。
  if (progress.collision_baseline && !runtime_.execution_unconfirmed_)
  {
    try
    {
      runtime_.energy_->setCollisionMatrix(*progress.collision_baseline);
    }
    catch (const std::exception &error)
    {
      runtime_.execution_unconfirmed_ = true;
      detail += std::string("；恢复执行前碰撞矩阵失败：") + error.what();
    }
  }
  try
  {
    detail = plan.policy->finish(runtime_.session.cancel_requested ? ExecutionOutcome::Canceled
                                                                 : ExecutionOutcome::Failed,
                                 plan.next_stage, progress.contact, detail);
  }
  catch (const std::exception &error)
  {
    runtime_.execution_unconfirmed_ = true;
    runtime_.owned_ = true;
    detail += std::string("；任务状态或场景清理未确认：") + error.what();
  }
  if (runtime_.execution_unconfirmed_) rollback_ = progress.collision_baseline;
  return detail;
}

// 操作员确认现场后调用。迟到的 goal 必须被拒绝或返回确定的动作终态。
void TaskExecutor::confirmRecovery()
{
  using namespace std::chrono_literals;
  if (acceptance_.valid())
  {
    if (acceptance_.wait_for(0s) != std::future_status::ready)
      throw std::runtime_error("仍未确认 MoveIt 是否接收旧轨迹");
    if (auto handle = acceptance_.get())
    {
      if (!terminal_.valid()) terminal_ = runtime_.execute_client_->async_get_result(handle);
      if (terminal_.wait_for(0s) != std::future_status::ready ||
          terminal_.get().code == rclcpp_action::ResultCode::UNKNOWN)
        throw std::runtime_error("旧轨迹仍无确定终态，禁止恢复");
    }
  }
  checkHardware();
  {
    std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
    const auto &j = runtime_.joints_;
    if (!j || std::abs((node_.now() - rclcpp::Time(j->header.stamp)).seconds()) > runtime_.max_joint_age_ ||
        runtime_.hardware_->store_done || runtime_.hardware_->pick_done ||
        runtime_.hardware_->storage_state == runtime_.hardware_->STORING)
      throw std::runtime_error("关节反馈过期或存矿握手未结束");
    for (int i = 1; i <= 6; ++i)
    {
      const auto name = "link_" + std::to_string(i) + "_joint";
      const size_t k = std::find(j->name.begin(), j->name.end(), name) - j->name.begin();
      if (k >= j->name.size() || k >= j->velocity.size() || !std::isfinite(j->velocity[k]) ||
          std::abs(j->velocity[k]) > .02)
        throw std::runtime_error("无法确认静止：" + name);
    }
  }
  std::lock_guard<std::mutex> scene(runtime_.scene_mutex_);
  if (rollback_) runtime_.energy_->setCollisionMatrix(*rollback_);
  const bool attached = runtime_.energy_->attached();
  checkHardware();
  runtime_.owned_ = attached || runtime_.contact_state_needs_review_;
  {
    std::lock_guard<std::mutex> state(runtime_.state_mutex_);
    runtime_.status_.object_attached = attached;
  }
  std::lock_guard<std::mutex> lock(runtime_.goal_mutex_);
  runtime_.active_goal_.reset();
  acceptance_ = {};
  terminal_ = {};
  rollback_.reset();
}
} // namespace engineer_mtc
