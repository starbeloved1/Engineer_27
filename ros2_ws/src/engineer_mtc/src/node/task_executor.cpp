#include "engineer_mtc/node/task_executor.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/shared/execution_plan.hpp"
#include <cmath>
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
  if (runtime_.hardware_->mode != runtime_.required_mode_.load() ||
      !runtime_.hardware_->tx_enabled || (runtime_.hardware_->gripper_state & 6))
    throw std::runtime_error("当前未取得自动控制权，或夹爪存在故障／堵转");
}

bool TaskExecutor::executionNeedsHardware()
{
  std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
  return runtime_.status_.phase == Status::EXECUTING ||
         runtime_.status_.phase == Status::WAITING_NEXT;
}

void TaskExecutor::updateHardware(engineer_msg::msg::HardwareStatus::ConstSharedPtr message)
{
  bool changed;
  {
    std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
    changed = runtime_.hardware_ && (runtime_.hardware_->control_epoch != message->control_epoch ||
                                     runtime_.hardware_->mode != message->mode);
    runtime_.hardware_ = message;
    runtime_.hardware_received_ = std::chrono::steady_clock::now();
  }
  uint8_t phase;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    phase = runtime_.status_.phase;
  }
  if (changed && (phase == Status::PLANNING || phase == Status::READY ||
                  phase == Status::EXECUTING || phase == Status::WAITING_NEXT))
  {
    Trigger::Response response;
    cancel(response);
    return;
  }
  // busy_ 也覆盖纯规划，plan_valid_ 仅表示有轨迹；两者均不要求发送使能。
  // 执行前仍由 checkStart 严格检查，执行及分步等待期间持续监测。
  if (executionNeedsHardware())
  {
    std::string reason = changed ? "硬件控制权发生变化" : "";
    try
    {
      checkHardware();
    }
    catch (const std::exception &e)
    {
      reason = e.what();
    }
    if (!reason.empty() && !runtime_.cancel_requested_)
    {
      RCLCPP_WARN(node_.get_logger(), "硬件监测取消任务: %s", reason.c_str());
      Trigger::Response response;
      cancel(response);
    }
  }
}

void TaskExecutor::checkTrajectoryLimits(
    const moveit_task_constructor_msgs::msg::Solution &solution)
{
  // 检查每个轨迹点，continuous 关节也须符合串口协议的 ±180° 范围。
  constexpr double pi = 3.14159265358979323846;
  for (const auto &segment : solution.sub_trajectory)
  {
    const auto &trajectory = segment.trajectory.joint_trajectory;
    for (const auto &point : trajectory.points)
    {
      if (point.positions.size() != trajectory.joint_names.size())
        throw std::runtime_error("关节轨迹位置数量不匹配");
      for (size_t i = 0; i < point.positions.size(); ++i)
      {
        const double q = point.positions[i];
        const bool gripper = trajectory.joint_names[i] == "gripper_state_joint";
        if (!std::isfinite(q) ||
            (gripper ? (q < -1e-10 || q > .01 + 1e-10) : std::abs(q) > pi + 1e-10))
          throw std::runtime_error("轨迹超出串口位置范围: " + trajectory.joint_names[i]);
      }
    }
  }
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
    // const double tolerance = gripper ? 1e-4 : 0.1;
    // if (std::abs(delta) > tolerance)
    if (!gripper && std::abs(delta) > 0.1)
      throw std::runtime_error("实际起点偏离规划: " + start.name[i]);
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

void TaskExecutor::startExecution(bool next, Trigger::Response &response)
{
  std::lock_guard<std::mutex> command(runtime_.command_mutex_);
  if (runtime_.busy_.exchange(true))
  {
    response.message = "任务忙，不排队";
    return;
  }
  try
  {
    if (runtime_.execution_unconfirmed_)
      throw std::runtime_error("旧轨迹是否停止或碰撞许可是否恢复尚未确认");
    uint8_t phase;
    {
      std::lock_guard<std::mutex> l(runtime_.state_mutex_);
      phase = runtime_.status_.phase;
      runtime_.cancel_requested_ = false;
    }
    if (!runtime_.plan_valid_ || !runtime_.current_plan_ ||
        (next ? phase != Status::WAITING_NEXT : phase != Status::READY))
      throw std::runtime_error(next ? "当前没有等待下一步的任务" : "没有可执行的完整新规划");
    if (next && runtime_.execution_mode_ != "step")
      throw std::runtime_error("next_stage 仅用于 step 模式");
    if (!next)
    {
      runtime_.execution_mode_ = node_.get_parameter("execution.mode").as_string();
      if (runtime_.execution_mode_ != "auto" && runtime_.execution_mode_ != "step")
        throw std::runtime_error("execution.mode 必须是 auto/step");
      {
        std::lock_guard<std::mutex> l(runtime_.state_mutex_);
        runtime_.status_.execution_mode = runtime_.execution_mode_;
      }
    }
    runtime_.required_mode_ = runtime_.current_plan_->required_mode;
    checkStart(runtime_.current_plan_->stages.at(runtime_.current_plan_->next_stage).solution);
    if (!runtime_.execute_client_->wait_for_action_server(std::chrono::seconds(2)))
      throw std::runtime_error("ExecuteTaskSolution 未就绪，请检查 move_group capability");
    if (runtime_.worker_.joinable())
      runtime_.worker_.join();
    runtime_.worker_ = std::thread(&TaskExecutor::runExecution, this);
    response.success = true;
    response.message = "执行请求已接受，请订阅 task_status 查看结果";
  }
  catch (const std::exception &e)
  {
    runtime_.busy_ = false;
    response.message = e.what();
  }
}

void TaskExecutor::runExecution()
{
  struct Release
  {
    std::atomic<bool> &flag;
    ~Release()
    {
      flag = false;
    }
  } release{runtime_.busy_};
  bool contact_in_progress = false;
  bool stopping_timed_out = false;
  std::optional<moveit_msgs::msg::AllowedCollisionMatrix> collision_baseline;
  auto &plan = *runtime_.current_plan_;
  try
  {
    while (plan.next_stage < plan.stages.size())
    {
      if (runtime_.cancel_requested_ || !rclcpp::ok())
        throw std::runtime_error("执行已取消");
      const auto index = plan.next_stage;
      checkStart(plan.stages[index].solution);
      feedback_.setStatus(Status::EXECUTING, index + 1, "执行本阶段，等待控制器及场景反馈");
      // 只备份实际场景，正常许可变化由阶段解内的节点执行。
      collision_baseline = runtime_.energy_->collisionMatrix();
      if (runtime_.cancel_requested_)
        throw std::runtime_error("执行已取消");
      Execute::Goal goal;
      goal.solution = plan.stages[index].solution;
      auto options = rclcpp_action::Client<Execute>::SendGoalOptions();
      std::weak_ptr<rclcpp::Node> weak = node_.shared_from_this();
      // runtime 归所属节点所有；先锁住节点，回调才可访问共享状态。
      auto *runtime = &runtime_;
      options.goal_response_callback = [weak, runtime](GoalHandle::SharedPtr handle)
      {
        if (auto node = weak.lock(); node && handle && runtime->cancel_requested_)
          runtime->execute_client_->async_cancel_goal(handle);
      };
      auto accepted = runtime_.execute_client_->async_send_goal(goal, options);
      const auto accept_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (accepted.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
        if (!rclcpp::ok() || std::chrono::steady_clock::now() > accept_deadline)
        {
          runtime_.cancel_requested_ = true;
          runtime_.execution_unconfirmed_ = true;
          throw std::runtime_error("执行服务未确认接收，需检查实际动作状态");
        }
      auto handle = accepted.get();
      if (!handle)
        throw std::runtime_error("执行请求被 MoveIt 拒绝");
      {
        std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
        runtime_.active_goal_ = handle;
      }
      contact_in_progress = plan.stages[index].contact_sensitive;
      if (runtime_.cancel_requested_)
        runtime_.execute_client_->async_cancel_goal(handle);
      double seconds = 0;
      for (const auto &segment : goal.solution.sub_trajectory)
        if (!segment.trajectory.joint_trajectory.points.empty())
        {
          const auto &t = segment.trajectory.joint_trajectory.points.back().time_from_start;
          seconds += t.sec + t.nanosec * 1e-9;
        }
      auto result = runtime_.execute_client_->async_get_result(handle);
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds * 1.5 + 10.);
      bool cancel_sent = runtime_.cancel_requested_;
      const auto stop_deadline = deadline + std::chrono::seconds(5);
      while (result.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
      {
        if (!rclcpp::ok())
          throw std::runtime_error("ROS 正在关闭");
        if (runtime_.cancel_requested_ && !cancel_sent)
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
      const auto completed = result.get();
      {
        std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
        runtime_.active_goal_.reset();
      }
      if (stopping_timed_out)
        throw std::runtime_error("控制器执行超时，已收到终态");
      if (runtime_.cancel_requested_)
        throw std::runtime_error("执行已取消");
      if (completed.code != rclcpp_action::ResultCode::SUCCEEDED || !completed.result ||
          completed.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        throw std::runtime_error(
            "阶段执行失败，MoveIt code=" +
            std::to_string(completed.result ? completed.result->error_code.val : 0));
      // 重试机制共用；阶段需要确认的业务状态由任务策略决定。
      bool confirmed = false;
      for (int retry = 0; retry < 20 && rclcpp::ok() && !runtime_.cancel_requested_; ++retry)
      {
        if (plan.policy->stageConfirmed(index))
        {
          confirmed = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      if (!confirmed)
        throw std::runtime_error("阶段反馈不符合预期：任务场景状态未确认");
      contact_in_progress = false;
      collision_baseline.reset();
      if (index + 1 == plan.stages.size())
      {
        runtime_.plan_valid_ = false;
        const auto detail = plan.policy->finish(ExecutionOutcome::Succeeded, index, false, "");
        plan.next_stage = plan.stages.size();
        feedback_.setStatus(Status::SUCCEEDED, index + 1, detail);
        return;
      }
      ++plan.next_stage;
      if (runtime_.execution_mode_ == "step")
      {
        feedback_.setStatus(Status::WAITING_NEXT, index + 1, "本阶段完成，等待 next_stage");
        return;
      }
    }
  }
  catch (const std::exception &e)
  {
    runtime_.plan_valid_ = false;
    if (rclcpp::ok())
    {
      std::string detail = e.what();
      // 收到终态后才回滚；停止未确认时不改变现场许可，继续阻止新任务。
      if (collision_baseline && !runtime_.execution_unconfirmed_)
      {
        try
        {
          runtime_.energy_->setCollisionMatrix(*collision_baseline);
        }
        catch (const std::exception &error)
        {
          runtime_.execution_unconfirmed_ = true;
          detail += std::string("；恢复执行前碰撞矩阵失败：") + error.what();
        }
      }
      try
      {
        detail = plan.policy->finish(runtime_.cancel_requested_ ? ExecutionOutcome::Canceled
                                                                : ExecutionOutcome::Failed,
                                     plan.next_stage, contact_in_progress, detail);
      }
      catch (const std::exception &error)
      {
        runtime_.execution_unconfirmed_ = true;
        runtime_.owned_ = true;
        detail += std::string("；任务状态或场景清理未确认：") + error.what();
      }
      feedback_.setStatus(runtime_.cancel_requested_ ? Status::CANCELED : Status::FAILED,
                          static_cast<uint8_t>(std::min(plan.next_stage + 1, plan.stages.size())),
                          detail);
    }
  }
}

void TaskExecutor::cancel(Trigger::Response &response)
{
  std::lock_guard<std::mutex> command(runtime_.command_mutex_);
  runtime_.cancel_requested_ = true;
  {
    std::lock_guard<std::mutex> lock(runtime_.planning_mutex_);
    if (runtime_.active_planning_task_)
      runtime_.active_planning_task_->preempt();
  }
  {
    std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
    if (runtime_.active_goal_)
      runtime_.execute_client_->async_cancel_goal(runtime_.active_goal_);
  }
  uint8_t phase, stage;
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    phase = runtime_.status_.phase;
    stage = runtime_.status_.stage;
  }
  // READY/WAITING_NEXT 已经没有正在求解或执行的工作；即使工作线程
  // 尚在退出，也要立即作废待执行解。活动工作则由其确认停止后发布终态。
  if (!runtime_.busy_ || phase == Status::READY || phase == Status::WAITING_NEXT)
  {
    runtime_.plan_valid_ = false;
    {
      std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
      runtime_.owned_ = runtime_.status_.object_attached || runtime_.contact_state_needs_review_ ||
                        runtime_.execution_unconfirmed_;
    }
    feedback_.setStatus(Status::CANCELED, stage, "任务已取消；保留实际持物状态，不自动松爪或回位");
  }
  response.success = true;
  response.message = "取消请求已接收；运动停止结果见 task_status";
}

} // namespace engineer_mtc
