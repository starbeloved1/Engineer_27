#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include <cmath>
#include <tf2_eigen/tf2_eigen.hpp>

namespace engineer_mtc
{
geometry_msgs::msg::PoseStamped TargetProcessor::selectTarget(bool manual)
{
  if (!manual && runtime_.session.token && snapshot_) return *snapshot_;
  return select(pick_, manual);
}

geometry_msgs::msg::PoseStamped TargetProcessor::selectExchangeTarget()
{
  if (runtime_.session.token && snapshot_) return *snapshot_;
  return select(exchange_, false);
}

geometry_msgs::msg::PoseStamped TargetProcessor::select(Input &input, bool manual)
{
  geometry_msgs::msg::PoseStamped target;
  std::vector<geometry_msgs::msg::PoseStamped> samples;
  {
    std::lock_guard<std::mutex> l(runtime_.input_mutex_);
    auto fresh = [this](const auto &stamp, double maximum)
    {
      const double age = (node_.now() - rclcpp::Time(stamp)).seconds();
      return age >= -.1 && age <= maximum;
    };
    if (!runtime_.joints_ || !fresh(runtime_.joints_->header.stamp, runtime_.max_joint_age_))
      throw std::runtime_error("缺少新鲜 /joint_states");
    if (manual)
    {
      if (!runtime_.manual_)
        throw std::runtime_error("未收到手动目标");
      target = *runtime_.manual_;
      if (target.header.frame_id.empty() || !fresh(target.header.stamp, input.settings.max_age))
        throw std::runtime_error("目标坐标系为空或过期");
      poseTransform(target.pose);
      return target;
    }
    if (!input.latest || input.settings.index >= static_cast<int>(input.latest->poses.size()))
      throw std::runtime_error("没有有效视觉目标");
    if (runtime_.session.token && input.token != runtime_.session.token)
      throw std::runtime_error("锁框代次已改变");
    samples = input.history.recent(node_.now().seconds(), input.settings.average_max_age,
                                   static_cast<size_t>(input.settings.average_samples),
                                   input.settings.max_age);
  }
  // 每帧先按自己的采集时刻变换到 base，避免相机 TF 的变化被混入均值。
  std::vector<geometry_msgs::msg::Pose> poses;
  poses.reserve(samples.size());
  for (const auto &sample : samples)
    poses.push_back(transformPose(targetInBase(sample)));
  target.header = samples.front().header; // 保留最旧样本时间戳，保守判断均值的新鲜度。
  target.header.frame_id = runtime_.robot_.base_frame;
  target.pose = averagePoses(poses);
  if ((node_.now() - rclcpp::Time(samples.back().header.stamp)).seconds() >
          input.settings.max_age ||
      (node_.now() - rclcpp::Time(target.header.stamp)).seconds() > input.settings.average_max_age)
    throw std::runtime_error("视觉取样在坐标变换期间已过期，请重试");
  return target;
}

Eigen::Isometry3d TargetProcessor::targetInBase(const geometry_msgs::msg::PoseStamped &target)
{
  auto pose = poseTransform(target.pose);
  if (target.header.frame_id != runtime_.robot_.base_frame)
    pose = tf2::transformToEigen(runtime_.tf_buffer_->lookupTransform(
               runtime_.robot_.base_frame, target.header.frame_id, target.header.stamp,
               rclcpp::Duration::from_seconds(.2))) *
           pose;
  return pose;
}

void TargetProcessor::previewTarget()
{
  if (runtime_.session.busy || runtime_.owned_)
    return;
  std::lock_guard<std::mutex> scene_lock(runtime_.scene_mutex_);
  if (runtime_.session.busy || runtime_.owned_)
    return;
  TargetSource source = TargetSource::Pick;
  bool manual = false;
  {
    std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
    if (runtime_.hardware_ && runtime_.hardware_->feedback_valid && !runtime_.hardware_->faulted &&
        runtime_.hardware_->mode == 3)
      source = TargetSource::Exchange;
    manual = source == TargetSource::Pick && runtime_.manual_ &&
             (!pick_.latest || rclcpp::Time(runtime_.manual_->header.stamp) >
                                   rclcpp::Time(pick_.latest->header.stamp));
  }
  if (preview_source_ != source)
  {
    feedback_.clearPreview();
    preview_source_ = source;
  }
  bool valid = false;
  try
  {
    if (source == TargetSource::Exchange)
      clearPickPreviewLocked();
    const auto target =
        source == TargetSource::Exchange ? select(exchange_, false) : select(pick_, manual);
    const auto pose = targetInBase(target);
    if (source == TargetSource::Exchange)
    {
      auto object = target;
      object.header.frame_id = runtime_.robot_.base_frame;
      object.pose = transformPose(pose);
      feedback_.publishObjectTarget(object);
      valid = true;
    }
    else
    {
      const auto now_steady = std::chrono::steady_clock::now();
      if (runtime_.preview_visible_ &&
          now_steady - runtime_.last_preview_update_ < std::chrono::seconds(1))
        valid = true;
      else
      {
        valid = runtime_.energy_->put(pose);
        if (valid)
          runtime_.last_preview_update_ = now_steady;
      }
    }
  }
  catch (const std::exception &)
  {
  }
  if (source == TargetSource::Pick)
  {
    if (!valid && runtime_.preview_visible_)
      runtime_.energy_->remove();
    runtime_.preview_visible_ = valid;
  }
  else if (!valid)
    feedback_.clearPreview();
  bool changed;
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    changed = runtime_.status_.target_valid != valid;
    runtime_.status_.target_valid = valid;
  }
  if (changed)
    feedback_.publishStatus();
}

void TargetProcessor::checkFreshJoints()
{
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  if (!runtime_.joints_)
    throw std::runtime_error("缺少新鲜 /joint_states");
  const double age = (node_.now() - rclcpp::Time(runtime_.joints_->header.stamp)).seconds();
  if (age < -.1 || age > runtime_.max_joint_age_)
    throw std::runtime_error("缺少新鲜 /joint_states");
}

bool TargetProcessor::ready(uint8_t mode)
{
  if (mode != 2 && mode != 3) return false;
  if (runtime_.supervised_ && runtime_.ready_mode_ != mode) return false;
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  auto &input = mode == 2 ? pick_ : exchange_;
  return input.ready && input.latest &&
         (node_.now() - rclcpp::Time(input.latest->header.stamp)).seconds() <= input.settings.max_age &&
         runtime_.lock_[mode - 2]->service_is_ready() &&
         runtime_.unlock_[mode - 2]->service_is_ready() &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() - input.received).count()
             <= input.settings.max_age;
}

void TargetProcessor::updateVision(MtcRuntime::Frame::ConstSharedPtr frame, TargetSource source)
{
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  auto &input = source == TargetSource::Exchange ? exchange_ : pick_;
  input.received = std::chrono::steady_clock::now();
  const double age = (node_.now() - rclcpp::Time(frame->targets.header.stamp)).seconds();
  input.ready = frame->ready && age >= -.1 && age <= input.settings.max_age;
  if (frame->token != input.token)
  {
    input.history = {};
    input.token = frame->token;
  }
  input.latest = geometry_msgs::msg::PoseArray::ConstSharedPtr(frame, &frame->targets);
  if (!input.ready)
    input.history = {};
  else
    input.history.push(frame->targets, input.settings.index, input.settings.average_samples,
                       input.settings.max_age);
}

void TargetProcessor::release()
{
  const auto token = runtime_.session.token.exchange(0);
  if (!token || !rclcpp::ok()) return;
  auto request = std::make_shared<MtcRuntime::Lock::Request>();
  request->token = token;
  auto &client = runtime_.unlock_[runtime_.session.required_mode.load() - 2];
  try
  {
    client->prune_pending_requests();
    client->async_send_request(request);
  }
  catch (const std::exception &e)
  {
    RCLCPP_WARN(node_.get_logger(), "视觉解锁请求失败: %s", e.what());
  }
}

void TargetProcessor::prepare(uint8_t mode)
{
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::duration<double>(runtime_.target_wait_timeout_);
  const auto token = runtime_.session.token.load();
  auto &input = mode == 2 ? pick_ : exchange_;
  auto &client = runtime_.lock_[mode - 2];
  snapshot_.reset();
  auto request = std::make_shared<MtcRuntime::Lock::Request>();
  request->token = token;
  auto pending = client->async_send_request(request);
  bool accepted = false;
  int previous = -1;
  try
  {
    while (rclcpp::ok() && Clock::now() < deadline)
    {
      if (runtime_.session.cancel_requested) throw std::runtime_error("视觉准备已取消");
      if (runtime_.automatic_) executor_.checkHardware();
      if (!accepted)
      {
        if (pending.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) continue;
        auto reply = pending.get();
        if (!reply->accepted) throw std::runtime_error(reply->message);
        accepted = true;
      }
      int count = -1;
      {
        std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
        if (input.token == token && input.ready) count = input.history.size();
      }
      if (count >= 0 && count != previous)
      {
        {
          std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
          runtime_.status_.samples = count;
          runtime_.status_.samples_required = input.settings.average_samples;
        }
        previous = count;
        feedback_.setStatus(Status::SAMPLING, 0, "已锁框，采集连续有效位姿");
      }
      if (count >= input.settings.average_samples)
      {
        snapshot_ = select(input, false);
        if (Clock::now() < deadline) return;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error(previous < 0 ? "等待目标锁框超时" : "连续有效视觉采样超时");
  }
  catch (...)
  {
    if (!accepted) client->remove_pending_request(pending.request_id);
    throw;
  }
}

void TargetProcessor::clearPickPreviewLocked()
{
  if (!runtime_.preview_visible_)
    return;
  if (!runtime_.energy_->removePreview())
    throw std::runtime_error("无法撤销未附着的取矿预览");
  runtime_.preview_visible_ = false;
}

void TargetProcessor::clearPickPreview()
{
  std::lock_guard<std::mutex> lock(runtime_.scene_mutex_);
  clearPickPreviewLocked();
}

void TargetProcessor::updateManual(geometry_msgs::msg::PoseStamped::ConstSharedPtr m)
{
  std::lock_guard<std::mutex> l(runtime_.input_mutex_);
  runtime_.manual_ = m;
}

} // namespace engineer_mtc
