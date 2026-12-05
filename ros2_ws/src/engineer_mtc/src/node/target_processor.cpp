#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include <cmath>
#include <tf2_eigen/tf2_eigen.hpp>

namespace engineer_mtc
{
geometry_msgs::msg::PoseStamped TargetProcessor::selectTarget(bool manual)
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
      if (target.header.frame_id.empty() || !fresh(target.header.stamp, runtime_.max_target_age_))
        throw std::runtime_error("目标坐标系为空或过期");
      poseTransform(target.pose);
      return target;
    }
    if (!runtime_.vision_ ||
        runtime_.target_index_ >= static_cast<int>(runtime_.vision_->poses.size()))
      throw std::runtime_error("没有有效视觉目标");
    samples = runtime_.vision_history_.recent(
        node_.now().seconds(), runtime_.target_average_max_age_,
        static_cast<size_t>(runtime_.target_average_samples_), runtime_.max_target_age_);
  }
  // 每帧先按自己的采集时刻变换到 base，避免相机 TF 的变化被混入均值。
  std::vector<geometry_msgs::msg::Pose> poses;
  poses.reserve(samples.size());
  for (const auto &sample : samples)
    poses.push_back(transformPose(targetInBase(sample)));
  target.header = samples.front().header; // 保留最旧样本时间戳，保守判断均值的新鲜度。
  target.header.frame_id = runtime_.settings_.base_frame;
  target.pose = averagePoses(poses);
  if ((node_.now() - rclcpp::Time(samples.back().header.stamp)).seconds() >
          runtime_.max_target_age_ ||
      (node_.now() - rclcpp::Time(target.header.stamp)).seconds() >
          runtime_.target_average_max_age_)
    throw std::runtime_error("视觉取样在坐标变换期间已过期，请重试");
  return target;
}

Eigen::Isometry3d TargetProcessor::targetInBase(const geometry_msgs::msg::PoseStamped &target)
{
  auto pose = poseTransform(target.pose);
  if (target.header.frame_id != runtime_.settings_.base_frame)
    pose = tf2::transformToEigen(runtime_.tf_buffer_->lookupTransform(
               runtime_.settings_.base_frame, target.header.frame_id, target.header.stamp,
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
  bool manual = false;
  {
    std::lock_guard<std::mutex> l(runtime_.input_mutex_);
    manual =
        runtime_.manual_ && (!runtime_.vision_ || rclcpp::Time(runtime_.manual_->header.stamp) >
                                                      rclcpp::Time(runtime_.vision_->header.stamp));
  }
  bool valid = false;
  try
  {
    const auto target = selectTarget(manual);
    const auto pose = targetInBase(target);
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
  catch (const std::exception &)
  {
  }
  if (!valid && runtime_.preview_visible_)
    runtime_.energy_->remove();
  runtime_.preview_visible_ = valid;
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

void TargetProcessor::updateVision(geometry_msgs::msg::PoseArray::ConstSharedPtr m)
{
  std::lock_guard<std::mutex> l(runtime_.input_mutex_);
  runtime_.vision_ = m;
  runtime_.vision_history_.push(*m, static_cast<size_t>(runtime_.target_index_),
                                static_cast<size_t>(runtime_.target_average_samples_),
                                runtime_.max_target_age_);
}

void TargetProcessor::updateManual(geometry_msgs::msg::PoseStamped::ConstSharedPtr m)
{
  std::lock_guard<std::mutex> l(runtime_.input_mutex_);
  runtime_.manual_ = m;
}

} // namespace engineer_mtc
