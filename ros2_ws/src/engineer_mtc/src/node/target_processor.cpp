#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include <cmath>
#include <tf2_eigen/tf2_eigen.hpp>

namespace engineer_mtc
{
geometry_msgs::msg::PoseStamped TargetProcessor::selectTarget(bool manual)
{
  return select(pick_, manual);
}

geometry_msgs::msg::PoseStamped TargetProcessor::selectExchangeTarget()
{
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
  // 规划和 READY 预览不检查执行使能，模拟控制器未激活时仍可规划。
  if (executor_.executionNeedsHardware() && !runtime_.cancel_requested_)
  {
    try
    {
      executor_.checkHardware();
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(node_.get_logger(), "硬件监测取消任务: %s", e.what());
      Trigger::Response response;
      executor_.cancel(response);
    }
  }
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
  if (runtime_.busy_ || runtime_.owned_)
    return;
  std::lock_guard<std::mutex> scene_lock(runtime_.scene_mutex_);
  if (runtime_.busy_ || runtime_.owned_)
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
        source == TargetSource::Exchange ? selectExchangeTarget() : selectTarget(manual);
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

void TargetProcessor::updateVision(geometry_msgs::msg::PoseArray::ConstSharedPtr message,
                                   TargetSource source)
{
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  auto &input = source == TargetSource::Exchange ? exchange_ : pick_;
  input.latest = message;
  input.history.push(*message, static_cast<size_t>(input.settings.index),
                     static_cast<size_t>(input.settings.average_samples), input.settings.max_age);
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
