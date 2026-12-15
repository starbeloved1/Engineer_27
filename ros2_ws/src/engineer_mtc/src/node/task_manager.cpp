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

void TaskManager::request(PlanRequest request, bool automatic, Response &response)
{
  std::unique_lock<std::mutex> command(command_mutex_);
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
    response.message = "视觉启动中或输入未就绪，请就绪后重新触发";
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
    if (runtime_.automatic_ && request == PlanRequest::Vision)
    {
      // 用户约定：每次取矿 start 均按空手开始，不继承旧任务的活动矿。
      std::lock_guard<std::mutex> command(command_mutex_);
      if (runtime_.session.cancel_requested)
        throw std::runtime_error("任务已取消");
      {
        std::lock_guard<std::mutex> scene_lock(runtime_.scene_mutex_);
        runtime_.energy_->clearActive();
      }
      runtime_.contact_state_needs_review_ = false;
      runtime_.owned_ = false;
      runtime_.preview_visible_ = false;
      {
        std::lock_guard<std::mutex> state_lock(runtime_.state_mutex_);
        runtime_.status_.object_attached = false;
      }
      feedback_.publishStatus();
      RCLCPP_INFO(node_.get_logger(), "取矿 start：已清除旧活动矿场景，按无附着开始");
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
      std::unique_lock<std::mutex> command(command_mutex_);
      if (runtime_.session.cancel_requested)
        throw std::runtime_error("执行已取消");
      if (index + 1 == plan.stages.size())
      {
        auto detail = plan.policy->finish(ExecutionOutcome::Succeeded, index, false, "");
        if (last && multi_.active() && multi_.last())
        {
          feedback_.setStatus(Status::EXECUTING, index + 1,
                              "第三矿已拔离，等待5秒后清除场景附着（不松爪）");
          const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
          // 整轮在清理前仍占用调度器，等待期间允许取消，不遗留跨任务延时操作。
          command.unlock();
          while (std::chrono::steady_clock::now() < deadline && rclcpp::ok() &&
                 !runtime_.session.cancel_requested)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
          command.lock();
          if (runtime_.session.cancel_requested || !rclcpp::ok())
            throw std::runtime_error("第三矿场景清理等待已取消");
          {
            std::lock_guard<std::mutex> scene_lock(runtime_.scene_mutex_);
            runtime_.energy_->releaseStored(runtime_.robot_.tip);
          }
          {
            std::lock_guard<std::mutex> state_lock(runtime_.state_mutex_);
            runtime_.status_.object_attached = false;
          }
          runtime_.owned_ = runtime_.contact_state_needs_review_ || runtime_.execution_unconfirmed_;
          detail = "第三矿已拔离，5秒后已清除场景附着（未发送松爪指令）";
        }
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
    // 首条状态只建立基线。所有模式都消费计数，忙时或条件不符不补发。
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
  if (changed &&
      (phase == Status::WAITING_TARGET || phase == Status::SAMPLING || phase == Status::PLANNING ||
       phase == Status::WAITING_STORAGE || phase == Status::READY || phase == Status::EXECUTING || phase == Status::WAITING_NEXT))
  {
    Response response;
    cancel(response, "控制模式或代次改变");
    return;
  }
  monitorHardware(changed);
  if (start_edge && !changed && message->mode == 2 && runtime_.automatic_ && multi_.enabled() &&
      !runtime_.session.busy && !runtime_.session.token)
  {
    Response response;
    request(PlanRequest::Vision, true, response);
    if (!response.success)
      RCLCPP_WARN(node_.get_logger(), "串口 START 未受理 %s", response.message.c_str());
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

} // namespace engineer_mtc
