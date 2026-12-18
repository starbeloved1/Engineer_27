#include "engineer_mtc/multi_pick/plan_queue.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/parameters.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include "engineer_mtc/shared/mtc_solver.hpp"
#include <set>

namespace engineer_mtc
{
namespace
{
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}

// Compare collision-relevant content only. Timestamps and the live arm change on every read.
std::string sceneMismatch(pick::Scene a, pick::Scene b)
{
  auto normalize = [](auto &s) {
    for (auto &obj : s.world.collision_objects)
      obj.header.stamp = builtin_interfaces::msg::Time{};
    for (auto &obj : s.robot_state.attached_collision_objects)
      obj.object.header.stamp = builtin_interfaces::msg::Time{};
    // MoveIt also exports unrelated camera and detection TFs. Objects and targets are
    // already in the planning frame. Only external frames referenced by geometry matter.
    std::set<std::string> used;
    for (const auto &obj : s.world.collision_objects)
      used.insert(obj.header.frame_id);
    for (const auto &obj : s.robot_state.attached_collision_objects)
      used.insert(obj.object.header.frame_id);
    if (!s.world.octomap.octomap.data.empty())
      used.insert(s.world.octomap.header.frame_id);
    auto &frames = s.fixed_frame_transforms;
    frames.erase(std::remove_if(frames.begin(), frames.end(),
                                [&](const auto &tf) { return !used.count(tf.header.frame_id); }),
                 frames.end());
    for (auto &tf : frames)
      tf.header.stamp = builtin_interfaces::msg::Time{};
    std::sort(frames.begin(), frames.end(), [](const auto &x, const auto &y) {
      return std::tie(x.header.frame_id, x.child_frame_id) <
             std::tie(y.header.frame_id, y.child_frame_id);
    });
    s.world.octomap.header.stamp = builtin_interfaces::msg::Time{};
    s.world.octomap.octomap.header.stamp = builtin_interfaces::msg::Time{};
    auto &objects = s.world.collision_objects;
    std::sort(objects.begin(), objects.end(), [](auto &x, auto &y) { return x.id < y.id; });
  };
  normalize(a);
  normalize(b);
  if (a.world != b.world)
    return "场景物体变化";
  if (a.allowed_collision_matrix != b.allowed_collision_matrix)
    return "碰撞矩阵变化";
  if (a.robot_state.attached_collision_objects != b.robot_state.attached_collision_objects)
    return "附着物变化";
  if (a.fixed_frame_transforms != b.fixed_frame_transforms)
    return "固定坐标变换变化";
  if (a.link_padding != b.link_padding || a.link_scale != b.link_scale ||
      a.robot_model_name != b.robot_model_name)
    return "机器人模型变化";
  return {};
}

std::string mismatch(const sensor_msgs::msg::JointState &actual,
                     const sensor_msgs::msg::JointState &expected, double start_tolerance)
{
  for (size_t i = 0; i < expected.name.size(); ++i)
  {
    const auto it = std::find(actual.name.begin(), actual.name.end(), expected.name[i]);
    const size_t n = it - actual.name.begin();
    if (it == actual.name.end() || n >= actual.position.size() || !std::isfinite(actual.position[n]))
      throw std::runtime_error("缺少关节反馈 " + expected.name[i]);
    const double delta = actual.position[n] - expected.position[i];
    if (expected.name[i] == "gripper_state_joint")
    {
      if (std::abs(delta) > 1e-4)
        return "夹爪与预期开度不同";
    }
    else if (std::abs(std::atan2(std::sin(delta), std::cos(delta))) > start_tolerance)
      return "存矿返回偏差 " + expected.name[i];
  }
  return {};
}
} // namespace

PlanQueue::PlanQueue(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
                     TargetProcessor &target, TaskExecutor &executor)
    : node_(node), runtime_(runtime), feedback_(feedback), target_(target), executor_(executor)
{
  enabled_ = parameters::read(node, "pick.background_planning", true);
  publisher_ =
      node.create_publisher<Queue>("~/pick_queue_status", rclcpp::QoS(1).reliable().transient_local());
  for (size_t i = 0; i < starts_.size(); ++i)
  {
    auto &s = starts_[i];
    s.position = parameters::read(node, i ? "pick.storage_second" : "pick.storage_first",
                                  std::vector<double>(6, 0.));
    if (s.position.size() != 6 ||
        !std::all_of(s.position.begin(), s.position.end(), [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument("存矿返回位需要六个有限关节角");
    for (int k = 1; k <= 6; ++k)
      s.name.push_back("link_" + std::to_string(k) + "_joint");
    s.name.push_back("gripper_state_joint");
    s.position.push_back(.01);
  }
}

PlanQueue::~PlanQueue()
{
  stop();
}

void PlanQueue::stop()
{
  if (!worker_.joinable())
    return;
  abort_ = true;
  {
    std::lock_guard<std::mutex> lock(runtime_.session.planning_mutex);
    if (runtime_.session.active_planning_task)
      runtime_.session.active_planning_task->preempt();
  }
  worker_.join();
}

void PlanQueue::publishLocked(bool force)
{
  if (!rclcpp::ok() || (!force && elapsed(last_) < .2))
    return;
  last_ = Clock::now();
  status_.header.stamp = node_.now();
  publisher_->publish(status_);
}

void PlanQueue::begin(const engineer_msg::msg::MineralLayout &layout, const std::vector<int64_t> &order)
{
  status_ = Queue{};
  status_.background_enabled = enabled_;
  status_.current_pick = 1;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    status_.task_id = runtime_.status_.task_id;
    status_.vision_token = runtime_.status_.vision_token;
  }
  for (size_t i = 0; i < order.size(); ++i)
  {
    auto &slot = status_.plans.emplace_back();
    slot.pick_index = i + 1;
    slot.target_id = order[i];
    geometry_msgs::msg::PoseStamped pose;
    pose.header = layout.header;
    pose.pose = layout.poses.at(order[i]);
    objects_[i] = runtime_.energy_->objectAt(target_.targetInBase(pose));
  }
  publishLocked();
}

pick::PlanningResult PlanQueue::compute(size_t index, pick::PlanningInput input, uint8_t source)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto &s = status_.plans.at(index);
    s.state = Slot::PLANNING;
    s.planning_source = source;
    s.candidates = 0;
    s.planning_seconds = 0;
    s.message.clear();
    auto &d = input.stats;
    d.task_id = status_.task_id;
    d.vision_token = status_.vision_token;
    d.target_id = s.target_id;
    d.pick_index = s.pick_index;
    d.planning_source = source;
    d.plan_attempt = ++s.plan_attempt;
    publishLocked();
  }
  MtcSolver solver(runtime_.session);
  return pick::solvePick(
      node_, solver, std::move(input),
      [&] { return runtime_.session.cancel_requested || (source == D::BACKGROUND && abort_); },
      [&](const D &d) {
        if (!rclcpp::ok())
          return;
        runtime_.diagnostics_pub_->publish(d);
        std::lock_guard<std::mutex> lock(mutex_);
        auto &s = status_.plans[index];
        s.candidates = d.candidates;
        s.planning_seconds = d.elapsed;
        publishLocked(false);
      });
}

void PlanQueue::forecast(size_t index)
{
  for (; index < results_.size() && !abort_ && !runtime_.session.cancel_requested; ++index)
  {
    try
    {
      pick::PlanningInput input{settings_, baseline_, objects_[index], starts_[index - 1], D{}};
      auto result = compute(index, std::move(input), D::BACKGROUND);
      std::lock_guard<std::mutex> lock(mutex_);
      if (abort_ || runtime_.session.cancel_requested)
        return;
      results_[index].emplace(std::move(result));
      status_.plans[index].state = Slot::READY;
      changed_.notify_all();
      publishLocked();
    }
    catch (const std::exception &e)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (abort_ || runtime_.session.cancel_requested || !rclcpp::ok())
        return;
      auto &s = status_.plans[index];
      s.state = Slot::FAILED;
      s.message = e.what();
      changed_.notify_all();
      publishLocked();
      return;
    }
  }
}

ExecutionPlan PlanQueue::take(size_t index, const geometry_msgs::msg::PoseStamped &pose)
{
  const auto start = Clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_.current_pick = index + 1;
    publishLocked();
  }
  feedback_.publishTrajectory(moveit_msgs::msg::DisplayTrajectory{});
  feedback_.clearPreview();
  auto input = pick::capture(node_, runtime_, target_, pose);
  std::optional<pick::PlanningResult> result;
  auto source = D::FOREGROUND;
  if (index && enabled_)
  {
    executor_.checkHardware();
    auto deviation = [&] {
      auto reason = mismatch(input.joints, starts_[index - 1], runtime_.start_tolerance_);
      return reason.empty() ? sceneMismatch(*baseline_, *input.scene) : reason;
    };
    auto reason = deviation();
    bool waited = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      auto &s = status_.plans[index];
      const auto wait = Clock::now();
      while (reason.empty() && !results_[index] && s.state != Slot::FAILED &&
             !runtime_.session.cancel_requested && rclcpp::ok())
      {
        waited = true;
        changed_.wait_for(lock, std::chrono::milliseconds(30));
      }
      if (waited)
        s.waiting_seconds = elapsed(wait);
      s.blocking_seconds = elapsed(start);
      if (runtime_.session.cancel_requested || !rclcpp::ok())
        throw std::runtime_error("取消等待预规划");
      if (s.state == Slot::FAILED)
        throw std::runtime_error("预规划失败 " + s.message);
    }
    if (waited)
    {
      input = pick::capture(node_, runtime_, target_, pose);
      reason = deviation();
    }
    if (!reason.empty())
    {
      RCLCPP_WARN(node_.get_logger(), "预规划失效 %s", reason.c_str());
      stop();
      std::lock_guard<std::mutex> lock(mutex_);
      for (size_t i = index; i < results_.size(); ++i)
      {
        results_[i].reset();
        status_.plans[i].state = Slot::INVALIDATED;
        status_.plans[i].invalidation_reason = reason;
      }
      publishLocked();
      source = D::REPLAN;
    }
    else
    {
      std::lock_guard<std::mutex> lock(mutex_);
      result = std::move(results_[index]);
      results_[index].reset();
    }
  }
  if (!result)
  {
    baseline_ = input.scene;
    settings_ = input.settings;
    try
    {
      result.emplace(compute(index, std::move(input), source));
    }
    catch (...)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      status_.plans[index].blocking_seconds = elapsed(start);
      throw;
    }
  }
  if (index)
    executor_.checkStart(result->plan.stages.at(0).solution);
  auto plan = pick::adopt(runtime_, feedback_, std::move(*result), pose.header.stamp);
  std::lock_guard<std::mutex> lock(mutex_);
  auto &s = status_.plans[index];
  s.cache_hit = s.planning_source == D::BACKGROUND;
  s.state = Slot::READY;
  s.blocking_seconds = elapsed(start);
  publishLocked();
  return plan;
}

void PlanQueue::executing(size_t index)
{
  std::lock_guard<std::mutex> lock(mutex_);
  status_.plans[index].state = Slot::EXECUTING;
  publishLocked();
  if (enabled_ && !worker_.joinable() && index + 1 < results_.size())
  {
    abort_ = false;
    worker_ = std::thread(&PlanQueue::forecast, this, index + 1);
  }
}

void PlanQueue::completed(size_t index)
{
  std::lock_guard<std::mutex> lock(mutex_);
  status_.plans[index].state = Slot::COMPLETED;
  publishLocked();
}

void PlanQueue::finish(uint8_t phase, const std::string &detail)
{
  stop();
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto &s : status_.plans)
  {
    if (s.state == Slot::COMPLETED || s.state == Slot::FAILED)
      continue;
    if (s.pick_index == status_.current_pick && phase != MtcRuntime::Status::CANCELED)
    {
      s.state = phase == MtcRuntime::Status::SUCCEEDED ? Slot::COMPLETED : Slot::FAILED;
      s.message = detail;
    }
    else
      s.state = Slot::CANCELED;
  }
  results_ = {};
  baseline_.reset();
  publishLocked();
}
} // namespace engineer_mtc
