#include "engineer_mtc/node/task_manager.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/task_planner.hpp"
#include "engineer_mtc/node/task_executor.hpp"

namespace engineer_mtc
{
using Status = MtcRuntime::Status;

uint8_t TaskManager::mode(uint64_t &epoch)
{
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  const auto &hw = runtime_.hardware_;
  if (!hw || !hw->feedback_valid || hw->faulted ||
      std::chrono::duration<double>(std::chrono::steady_clock::now() - runtime_.hardware_received_)
              .count() > runtime_.hardware_timeout_ ||
      std::abs((node_.now() - rclcpp::Time(hw->header.stamp)).seconds()) >
          runtime_.hardware_timeout_)
    return 0;
  epoch = hw->control_epoch;
  return hw->mode;
}

void TaskManager::monitor()
{
  const auto token = runtime_.session.token.load();
  uint64_t epoch = 0;
  const auto current = mode(epoch);
  const bool ready = target_.ready(current);
  bool changed;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    auto &s = runtime_.status_;
    changed = s.hardware_mode != current || s.vision_ready != ready;
    s.hardware_mode = current;
    s.vision_ready = ready;
  }
  if (changed)
    feedback_.publishStatus();
  if (token && token == runtime_.session.token && !runtime_.session.cancel_requested &&
      (current != runtime_.session.required_mode || epoch != runtime_.session.required_epoch ||
       (runtime_.session.capture_token && runtime_.supervised_ && runtime_.ready_mode_ != current)))
  {
    Response response;
    cancel(response, "控制模式、代次或视觉链路已改变");
  }
}

void TaskManager::request(PlanRequest request, bool automatic, Response &response, bool serial)
{
  std::unique_lock<std::mutex> command(command_mutex_);
  if (serial && (!pending_start_ || std::chrono::steady_clock::now() >= *pending_start_))
    return;
  if (automatic != runtime_.automatic_)
  {
    response.message = automatic ? "手动模式请调用 plan" : "自动模式请调用 start";
    return;
  }
  if (runtime_.session.busy || plan_valid_)
  {
    response.message = "已有任务，请先完成或取消";
    return;
  }
  if (runtime_.execution_unconfirmed_)
  {
    response.message = "旧轨迹停止或碰撞许可恢复尚未确认";
    return;
  }
  uint64_t epoch = 0;
  const auto current = mode(epoch);
  const bool vision = request == PlanRequest::Vision;
  if (current != 2 && !(vision && current == 3))
  {
    response.message = "硬件反馈失效或当前模式不支持该任务";
    return;
  }
  const bool batch = vision && current == 2 && multi_.enabled();
  if (request == PlanRequest::Manual && multi_.enabled())
  {
    response.message = "手动目标测试请先关闭 pick.multi_target";
    return;
  }
  if (batch && automatic && !multi_.available())
  {
    response.message = "自动多矿需要串口存矿接口";
    return;
  }
  if (vision && !target_.ready(current))
  {
    response.message = serial ? "等待视觉就绪" : "视觉启动中或输入未就绪，请就绪后重新触发";
    return;
  }
  if (serial && !runtime_.execute_client_->action_server_is_ready())
  {
    response.message = "等待 MoveIt 执行服务";
    return;
  }
  if (current == 3)
    request = PlanRequest::Exchange;
  runtime_.session.required_mode = current;
  runtime_.session.required_epoch = epoch;
  if (automatic)
  {
    try
    {
      executor_.checkHardware();
    }
    catch (const std::exception &e)
    {
      response.message = e.what();
      return;
    }
  }
  if (worker_.joinable())
    worker_.join();
  pending_start_.reset();
  expiry_notice_until_ = {};
  runtime_.session.busy = true;
  runtime_.session.cancel_requested = false;
  cancel_reason_.clear();
  current_plan_.reset();
  uint64_t id;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    auto &s = runtime_.status_;
    id = ++s.task_id;
    s.vision_token = vision ? std::chrono::system_clock::now().time_since_epoch().count() : 0;
    if (vision) runtime_.session.token = s.vision_token;
    s.required_mode = current;
    s.hardware_mode = current;
    s.task_type = current == 3                    ? Status::TASK_EXCHANGE
                  : request == PlanRequest::Place ? Status::TASK_PLACE
                                                  : Status::TASK_PICK;
    s.samples = s.samples_required = 0;
    s.target_valid = false;
    s.multi_target = batch;
    s.pick_total = batch ? 3 : 0;
    s.pick_index = s.target_id = 0;
  }
  if (multi_.enabled()) feedback_.clearLayout();
  feedback_.setStatus(vision ? Status::WAITING_TARGET : Status::PLANNING, 0,
                      batch ? "等待六矿布局" : vision ? "等待本次任务锁框" : "准备测试任务");
  if (automatic)
  {
    worker_ = std::thread(
        [this, request]
        {
          Response result;
          run(request, result);
        });
    response.success = true;
    response.message = "已受理 task_id=" + std::to_string(id) + "，结果见 task_status";
    return;
  }
  command.unlock();
  run(request, response);
}

void TaskManager::run(PlanRequest request, Response &response)
{
  try
  {
    if (request == PlanRequest::Vision || request == PlanRequest::Manual)
    {
      // 用户约定：每次取矿 plan/start 均按空手开始，不继承旧任务的活动矿。
      if (runtime_.session.cancel_requested)
        throw std::runtime_error("任务已取消");
      {
        std::lock_guard<std::mutex> scene_lock(runtime_.scene_mutex_);
        runtime_.energy_->clearActive();
      }
      std::lock_guard<std::mutex> command(command_mutex_);
      if (runtime_.session.cancel_requested)
        throw std::runtime_error("任务已取消");
      runtime_.contact_state_needs_review_ = false;
      runtime_.owned_ = false;
      runtime_.preview_visible_ = false;
      {
        std::lock_guard<std::mutex> state_lock(runtime_.state_mutex_);
        runtime_.status_.object_attached = false;
      }
      feedback_.publishStatus();
      RCLCPP_INFO(node_.get_logger(), "取矿 plan/start：已清除旧活动矿场景，按无附着开始");
    }
    if (request == PlanRequest::Vision && multi_.enabled())
    {
      const auto layout = target_.prepare(2, true);
      target_.release();
      feedback_.publishLayout(*layout);
      multi_.begin(layout);
      queue_.begin(*layout, multi_.order());
      planCurrentPick();
    }
    else
    {
      if (runtime_.session.token)
        target_.prepare(runtime_.session.required_mode);
      if (request == PlanRequest::Vision) target_.release();
      if (runtime_.session.cancel_requested)
        throw std::runtime_error("任务已取消");
      feedback_.setStatus(Status::PLANNING, 0, "正在规划");
      commit(planner_.plan(request));
    }
    if (runtime_.automatic_)
    {
      executor_.prepareAutomatic();
      runExecution();
      return;
    }
    response.message = waitForExecution();
    response.success = true;
  }
  catch (const std::exception &error)
  {
    response.message = failTask(error);
  }
  runtime_.session.busy = false;
}

void TaskManager::planCurrentPick()
{
  if (runtime_.automatic_) executor_.checkHardware();
  const auto target = multi_.currentTarget();
  commit(queue_.take(multi_.index(), target));
}

std::string TaskManager::waitForExecution()
{
  std::lock_guard<std::mutex> command(command_mutex_);
  if (runtime_.session.cancel_requested)
    throw std::runtime_error("规划已取消");
  const std::string detail = multi_.active() && !multi_.available()
      ? "仅规划预览，执行多矿需要串口存矿接口"
      : "已规划，点击执行开始当前任务";
  feedback_.setStatus(Status::READY, 0, detail);
  return detail;
}

std::string TaskManager::failTask(const std::exception &error)
{
  std::lock_guard<std::mutex> command(command_mutex_);
  if (runtime_.owned_)
  {
    try
    {
      runtime_.owned_ = runtime_.contact_state_needs_review_ || runtime_.energy_->attached();
    }
    catch (...)
    {
      runtime_.execution_unconfirmed_ = true;
    }
  }
  const std::string detail = runtime_.session.cancel_requested ? cancel_reason_ : error.what();
  finish(runtime_.session.cancel_requested ? Status::CANCELED : Status::FAILED, 0, detail);
  return detail;
}

void TaskManager::finish(uint8_t phase, uint8_t stage, const std::string &detail)
{
  plan_valid_ = false;
  if (multi_.active()) queue_.finish(phase, detail);
  multi_.reset();
  runtime_.session.token = 0;
  target_.release();
  feedback_.setStatus(phase, stage, detail);
}

void TaskManager::commit(ExecutionPlan result)
{
  std::lock_guard<std::mutex> commit(command_mutex_);
  if (runtime_.session.cancel_requested)
    throw std::runtime_error("规划已取消");
  if (result.preview.trajectory.empty())
    throw std::runtime_error("完整解没有运动轨迹");
  current_plan_ = std::make_unique<ExecutionPlan>(std::move(result));
  runtime_.session.required_mode = current_plan_->required_mode;
  feedback_.publishTrajectory(current_plan_->preview);
  plan_valid_ = true;
}

void TaskManager::replay(Response &response)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (runtime_.session.busy || (!current_plan_ || current_plan_->preview.trajectory.empty()))
  {
    response.message = "当前没有可重播的完整规划";
    return;
  }
  feedback_.publishTrajectory(current_plan_->preview);
  response.success = true;
  response.message = "已重播完整规划（仅动画预览）";
}

void TaskManager::startExecution(bool next, Response &response)
{
  if (runtime_.automatic_)
  {
    response.message = "自动模式请调用 start";
    return;
  }
  std::lock_guard<std::mutex> command(command_mutex_);
  if (runtime_.session.busy.exchange(true))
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
      runtime_.session.cancel_requested = false;
    }
    if (!plan_valid_ || !current_plan_ ||
        (next ? phase != Status::WAITING_NEXT : phase != Status::READY))
      throw std::runtime_error(next ? "当前没有等待下一步的任务" : "没有可执行的完整新规划");
    if (multi_.active() && !multi_.available())
      throw std::runtime_error("多矿存矿接口未就绪，当前可重播规划或取消");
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
    runtime_.session.required_mode = current_plan_->required_mode;
    executor_.checkStart(current_plan_->stages.at(current_plan_->next_stage).solution);
    if (!runtime_.execute_client_->wait_for_action_server(std::chrono::seconds(2)))
      throw std::runtime_error("ExecuteTaskSolution 未就绪，请检查 move_group capability");
    if (worker_.joinable())
      worker_.join();
    feedback_.setStatus(Status::EXECUTING, current_plan_->next_stage + 1, "准备执行");
    worker_ = std::thread(&TaskManager::runExecution, this);
    response.success = true;
    response.message = "执行请求已接受，请订阅 task_status 查看结果";
  }
  catch (const std::exception &e)
  {
    runtime_.session.busy = false;
    response.message = e.what();
  }
}

void TaskManager::runExecution()
{
  struct Release
  {
    std::atomic<bool> &flag;
    ~Release() { flag = false; }
  } release{runtime_.session.busy};
  try
  {
    while (true)
    {
      const bool last = !multi_.active() || multi_.last();
      if (multi_.active() && !current_plan_->next_stage) queue_.executing(multi_.index());
      if (!executePlan(last) || last) return;

      // 前两矿必须先完成存矿交接，才能接管预规划结果。
      queue_.completed(multi_.index());
      multi_.storeAndAdvance();
      current_plan_.reset();
      planCurrentPick();
      if (!runtime_.automatic_)
      {
        waitForExecution();
        return;
      }
      executor_.prepareAutomatic();
    }
  }
  catch (const std::exception &error)
  {
    failTask(error);
  }
}

// 单次计划完成后由业务决定是否结束整轮。异常在此按阶段现场恢复。
bool TaskManager::executePlan(bool last)
{
  TaskExecutor::StageProgress progress;
  auto &plan = *current_plan_;
  try
  {
    while (plan.next_stage < plan.stages.size())
    {
      const auto index = plan.next_stage;
      executor_.executeStage(plan, progress);
      std::lock_guard<std::mutex> command(command_mutex_);
      if (runtime_.session.cancel_requested)
        throw std::runtime_error("执行已取消");
      if (index + 1 == plan.stages.size())
      {
        const auto detail = plan.policy->finish(ExecutionOutcome::Succeeded, index, false, "");
        plan.next_stage = plan.stages.size();
        plan_valid_ = false;
        if (last) finish(Status::SUCCEEDED, index + 1, detail);
        return true;
      }
      ++plan.next_stage;
      if (runtime_.execution_mode_ == "step")
      {
        feedback_.setStatus(Status::WAITING_NEXT, index + 1, "本阶段完成，等待 next_stage");
        return false;
      }
    }
  }
  catch (const std::exception &e)
  {
    if (rclcpp::ok())
    {
      std::string detail = e.what();
      {
        std::lock_guard<std::mutex> command(command_mutex_);
        if (runtime_.session.cancel_requested && !cancel_reason_.empty())
          detail = cancel_reason_ + "：" + detail;
      }
      detail = executor_.recover(plan, progress, std::move(detail));
      std::lock_guard<std::mutex> command(command_mutex_);
      finish(runtime_.session.cancel_requested ? Status::CANCELED : Status::FAILED,
             static_cast<uint8_t>(std::min(plan.next_stage + 1, plan.stages.size())), detail);
    }
  }
  return false;
}

bool TaskManager::executionNeedsHardware()
{
  std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
  return (runtime_.automatic_ && (runtime_.status_.phase == Status::WAITING_TARGET ||
                                  runtime_.status_.phase == Status::SAMPLING ||
                                  runtime_.status_.phase == Status::PLANNING)) ||
         runtime_.status_.phase == Status::EXECUTING ||
         runtime_.status_.phase == Status::WAITING_NEXT;
}

void TaskManager::updateHardware(engineer_msg::msg::HardwareStatus::ConstSharedPtr message)
{
  bool changed, start_edge;
  {
    std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
    const auto &previous = runtime_.hardware_;
    // 首条状态只建立基线。忙时消费上升沿，空闲时允许短暂等待就绪。
    start_edge = previous && previous->feedback_valid && message->feedback_valid &&
                 message->start_sequence > previous->start_sequence;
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
  bool retry = false;
  if (runtime_.automatic_ && multi_.enabled())
  {
    std::lock_guard<std::mutex> command(command_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (pending_start_ && now >= *pending_start_)
    {
      pending_start_.reset();
      expiry_notice_until_ = now + std::chrono::seconds(3);
      RCLCPP_WARN(node_.get_logger(), "START 等待超时：%s", pending_reason_.c_str());
    }
    if (changed || message->mode != 2 || !message->feedback_valid || message->faulted ||
        (message->gripper_state & 6) || message->storage_state == message->STORING ||
        message->store_done || runtime_.session.busy || runtime_.session.token ||
        plan_valid_ || runtime_.execution_unconfirmed_)
      pending_start_.reset();
    else
    {
      if (start_edge && !pending_start_ &&
          std::abs((node_.now() - rclcpp::Time(message->header.stamp)).seconds()) <= runtime_.hardware_timeout_)
      {
        pending_start_ = now + std::chrono::seconds(3);
        expiry_notice_until_ = {};
        pending_reason_.clear();
      }
      retry = pending_start_.has_value();
    }
  }
  if (changed &&
      (phase == Status::WAITING_TARGET || phase == Status::SAMPLING || phase == Status::PLANNING ||
       phase == Status::WAITING_STORAGE || phase == Status::READY || phase == Status::EXECUTING || phase == Status::WAITING_NEXT))
  {
    Response response;
    cancel(response, "控制模式或代次改变");
    return;
  }
  monitorHardware(changed);
  if (retry)
  {
    Response response;
    request(PlanRequest::Vision, true, response, true);
    std::lock_guard<std::mutex> command(command_mutex_);
    if (pending_start_ && !response.message.empty()) pending_reason_ = response.message;
  }
}

void TaskManager::monitorHardware(bool changed)
{
  // 自动任务从取样开始监测发送使能，手动任务从执行开始监测。
  if (!executionNeedsHardware() || runtime_.session.cancel_requested)
    return;
  std::string reason = changed ? "硬件控制权发生变化" : "";
  try
  {
    executor_.checkHardware();
  }
  catch (const std::exception &e)
  {
    reason = e.what();
  }
  if (!reason.empty() && !runtime_.session.cancel_requested)
  {
    RCLCPP_WARN(node_.get_logger(), "硬件监测取消任务: %s", reason.c_str());
    Response response;
    cancel(response, reason);
  }
}

void TaskManager::shutdown()
{
  runtime_.session.cancel_requested = true;
  {
    std::lock_guard<std::mutex> lock(runtime_.session.planning_mutex);
    if (runtime_.session.active_planning_task) runtime_.session.active_planning_task->preempt();
  }
  if (rclcpp::ok())
    executor_.cancelGoal();
  if (worker_.joinable())
    worker_.join();
  if (multi_.active())
  {
    queue_.finish(Status::CANCELED, "节点退出");
    multi_.reset();
  }
}

void TaskManager::cancel(Response &response, const std::string &reason)
{
  std::lock_guard<std::mutex> command(command_mutex_);
  if (pending_start_)
  {
    pending_start_.reset();
    response.success = true;
    response.message = "已撤销待启动请求";
    return;
  }
  if (!runtime_.session.busy && !plan_valid_)
  {
    response.success = true;
    response.message = "当前没有活动任务";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    const auto phase = runtime_.status_.phase;
    if (phase == Status::SUCCEEDED || phase == Status::FAILED || phase == Status::CANCELED)
    {
      response.success = true;
      response.message = "任务已结束";
      return;
    }
  }
  if (!runtime_.session.cancel_requested)
    cancel_reason_ = reason;
  runtime_.session.cancel_requested = true;
  {
    std::lock_guard<std::mutex> lock(runtime_.session.planning_mutex);
    if (runtime_.session.active_planning_task)
      runtime_.session.active_planning_task->preempt();
  }
  executor_.cancelGoal();
  uint8_t phase, stage;
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    phase = runtime_.status_.phase;
    stage = runtime_.status_.stage;
  }
  // READY/WAITING_NEXT 仍可能有后台预规划，finish 负责回收。
  // 尚在退出，也要立即作废待执行解。活动工作则由其确认停止后发布终态。
  if (!runtime_.session.busy || phase == Status::READY || phase == Status::WAITING_NEXT)
  {
    {
      std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
      runtime_.owned_ = runtime_.status_.object_attached || runtime_.contact_state_needs_review_ ||
                        runtime_.execution_unconfirmed_;
    }
    finish(Status::CANCELED, stage, reason + "，保留实际持物状态");
  }
  response.success = true;
  response.message = "取消请求已接收；运动停止结果见 task_status";
}


void TaskManager::recover(Response &response)
{
  std::lock_guard<std::mutex> command(command_mutex_);
  if (runtime_.session.busy || plan_valid_ || pending_start_ || !runtime_.execution_unconfirmed_)
  {
    response.message = "只允许在无活动任务且 MTC 锁定时恢复";
    return;
  }
  uint64_t epoch = 0;
  const auto current = mode(epoch);
  if (current != 2 && current != 3)
  {
    response.message = "请先恢复硬件控制权";
    return;
  }
  runtime_.session.required_epoch = epoch;
  runtime_.session.required_mode = current;
  try
  {
    executor_.confirmRecovery();
    current_plan_.reset();
    feedback_.publishStatus();
    runtime_.execution_unconfirmed_ = false;
    response.success = true;
    response.message = "已解除 MTC 锁定，请核实持矿状态后重新发起任务";
  }
  catch (const std::exception &e)
  {
    response.message = e.what();
  }
}

void TaskManager::publishHealth()
{
  using Health = engineer_msg::msg::RecoveryStatus;
  Health h;
  h.header.stamp = node_.now();
  uint64_t epoch = 0;
  const auto current = mode(epoch);
  engineer_msg::msg::HardwareStatus::ConstSharedPtr hw;
  {
    std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
    hw = runtime_.hardware_;
  }
  if (hw)
  {
    h.control_epoch = epoch;
    h.start_sequence = hw->start_sequence;
  }
  h.state = Health::WAITING;
  if (hw && hw->faulted)
  {
    h.state = Health::HARDWARE_LOCKED;
    h.message = "硬件锁定，核实现场后重启：" + hw->error;
  }
  else if (runtime_.execution_unconfirmed_)
  {
    h.state = Health::VERIFY_STOP;
    h.message = "MTC 锁定，请确认机械臂停止和持矿状态后尝试恢复";
  }
  else if (!current)
    h.message = hw && !hw->error.empty() ? hw->error : "等待有效硬件反馈";
  else if (current == 1)
    h.message = "下位机手动控制";
  else if (hw->storage_state == hw->STORING)
    h.message = "下位机存矿中";
  else if (hw->gripper_state & 6)
    h.message = "等待夹爪故障解除";
  else if (!hw->tx_enabled)
    h.message = "等待控制器接管";
  else if (!runtime_.execute_client_->action_server_is_ready())
    h.message = "等待 MoveIt 执行服务";
  else if (!runtime_.session.busy && !runtime_.session.token && !target_.ready(current))
    h.message = "等待视觉就绪";
  else
  {
    h.state = Health::NORMAL;
    h.message = "控制链正常";
  }
  {
    std::lock_guard<std::mutex> command(command_mutex_);
    if (pending_start_ && !current)
    {
      pending_start_.reset();
      RCLCPP_WARN(node_.get_logger(), "START 等待结束：%s", pending_reason_.c_str());
    }
    h.start_pending = pending_start_.has_value();
    if (h.state == Health::NORMAL && current == 2 && runtime_.automatic_ && multi_.enabled() &&
        !runtime_.session.busy && !runtime_.session.token && !plan_valid_ && !h.start_pending &&
        !hw->store_done && !hw->pick_done && !hw->start)
    {
      h.ready = multi_.available();
      if (!h.ready)
      {
        h.state = Health::WAITING;
        h.message = "等待存矿接口";
      }
    }
    if (h.start_pending)
    {
      h.state = Health::WAITING;
      h.message = "START 等待中，可取消 · " + pending_reason_;
    }
    else if (current == 2 && h.state <= Health::WAITING &&
             std::chrono::steady_clock::now() < expiry_notice_until_)
      h.message = "START 已过期，需重新触发 · " + h.message;
  }
  runtime_.recovery_pub_->publish(h);
}
} // namespace engineer_mtc
