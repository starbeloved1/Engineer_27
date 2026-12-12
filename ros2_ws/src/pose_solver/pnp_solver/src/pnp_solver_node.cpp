#include "pnp_solver/pnp_solver_node.hpp"
#include "pnp_solver/target_pairing.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <set>
#include <stdexcept>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace pnp_solver
{
namespace
{
int64_t stampNs(const std_msgs::msg::Header& header)
{
  return int64_t(header.stamp.sec) * 1000000000LL + header.stamp.nanosec;
}

void invalidate(engineer_msg::msg::CorePoseArray& array, const std::string& reason)
{
  array.valid = false;
  array.message = reason;
  for (auto& core : array.cores)
  {
    core.valid = false;
    core.message = reason;
    core.pose = geometry_msgs::msg::Pose();
  }
}

geometry_msgs::msg::Pose toPose(const PoseEstimate& estimate)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = estimate.tvec_mm[0] / 1000.0;
  pose.position.y = estimate.tvec_mm[1] / 1000.0;
  pose.position.z = estimate.tvec_mm[2] / 1000.0;
  cv::Matx33d rotation;
  cv::Rodrigues(estimate.rvec, rotation);
  tf2::Matrix3x3 matrix(rotation(0, 0), rotation(0, 1), rotation(0, 2),
                       rotation(1, 0), rotation(1, 1), rotation(1, 2),
                       rotation(2, 0), rotation(2, 1), rotation(2, 2));
  tf2::Quaternion q;
  matrix.getRotation(q);
  q.normalize();
  pose.orientation = tf2::toMsg(q);
  return pose;
}

geometry_msgs::msg::Pose axisPose(geometry_msgs::msg::Pose pose, const cv::Vec3d& object_axis)
{
  const auto& orientation = pose.orientation;
  const tf2::Quaternion rotation(orientation.x, orientation.y, orientation.z, orientation.w);
  const auto axis = tf2::quatRotate(rotation,
      tf2::Vector3(object_axis[0], object_axis[1], object_axis[2])).normalized();
  // 与取矿 zAxisPose 一样，只保留目标轴向；在最终参考系中构造 +Z 到轴向的最短旋转。
  auto q = tf2::shortestArcQuat(tf2::Vector3(0, 0, 1), axis);
  q.normalize();
  pose.orientation = tf2::toMsg(q);
  return pose;
}
}  // namespace

PnpSolverNode::PnpSolverNode(const rclcpp::NodeOptions& options) : Node("pnp_solver", options)
{
  auto path = std::filesystem::path(declare_parameter<std::string>(
      "object_points_path", "config/core_points.yaml"));
  if (path.is_relative()) path = std::filesystem::path(
      ament_index_cpp::get_package_share_directory("pnp_solver")) / path;
  max_age_ = declare_parameter("max_target_age", 1.5);
  pair_iou_ = declare_parameter("pair_iou_threshold", 0.3);
  tf_timeout_ = declare_parameter("tf_timeout", 0.05);
  target_frame_ = declare_parameter<std::string>("target_frame", "camera_link");
  const auto axis = declare_parameter<std::vector<double>>("object_axis_xyz", {1.0, 0.0, 0.0});
  if (axis.size() != 3 || !std::all_of(axis.begin(), axis.end(),
      [](double value) { return std::isfinite(value); }))
    throw std::invalid_argument("object_axis_xyz 须为原始几何坐标系中的三个有限数");
  object_axis_ = cv::Vec3d(axis[0], axis[1], axis[2]);
  const double axis_length = cv::norm(object_axis_);
  if (!std::isfinite(axis_length) || axis_length < 1e-9)
    throw std::invalid_argument("object_axis_xyz 不能是零向量");
  object_axis_ /= axis_length;
  const auto detection_topic = declare_parameter<std::string>("detection_topic", "/pose_solver/detections");
  const auto info_topic = declare_parameter<std::string>("camera_info_topic", "/camera/camera/color/camera_info");
  const auto output_topic = declare_parameter<std::string>("output_topic", "/pose_solver/core_observations");
  const auto pose_topic = declare_parameter<std::string>("pose_topic", "/pose_solver/object_poses");
  if (!std::isfinite(max_age_) || max_age_ <= 0 || !std::isfinite(pair_iou_) || pair_iou_ <= 0 ||
      pair_iou_ > 1 || !std::isfinite(tf_timeout_) || tf_timeout_ < 0 || detection_topic.empty() ||
      info_topic.empty() || output_topic.empty() || pose_topic.empty())
    throw std::invalid_argument("时效、配对、TF 超时或话题配置无效");
  std::set<std::string> outputs;
  for (const auto& topic : {output_topic, pose_topic})
    outputs.insert(get_node_topics_interface()->resolve_topic_name(topic));
  if (outputs.size() != 2) throw std::invalid_argument("完整观测与简化位姿输出必须使用不同话题");
  SolverSettings settings;
  settings.iterations = declare_parameter("ransac_iterations", 3000);
  settings.reprojection_error = declare_parameter("ransac_reprojection_error", 3.5);
  settings.confidence = declare_parameter("ransac_confidence", 0.99);
  settings.min_inliers = declare_parameter("min_inliers", 4);
  solver_ = std::make_unique<PnpSolver>(loadObjectPoints(path.string()), settings);
  const int window = declare_parameter("filter_window_size", 3);
  const int points = declare_parameter("filter_min_points", 4);
  if (window <= 0 || points <= 0) throw std::invalid_argument("滤波窗口与点数必须大于零");
  filter_ = std::make_unique<KeypointFilter>(window, points);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  observation_pub_ = create_publisher<Observations>(output_topic, 1);
  frame_pub_ = create_publisher<engineer_msg::msg::VisionFrame>(pose_topic + "/session", 1);
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(pose_topic, 1);
  status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", 1);
  info_sub_ = create_subscription<CameraInfo>(info_topic, rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr message) { onCameraInfo(message); });
  detection_sub_ = create_subscription<Detections>(detection_topic, rclcpp::QoS(1),
      [this](Detections::ConstSharedPtr message) { onDetections(message); });
  timer_ = create_wall_timer(std::chrono::duration<double>(std::min(0.2, max_age_ / 2)),
                             [this]() { watchdog(); });
  RCLCPP_INFO(get_logger(), "关键点 → 北理滤波／配对／PnP → 包内 TF／轴向 Z，目标系=%s，无 TCP 偏移",
              target_frame_.empty() ? "沿用光学系" : target_frame_.c_str());
}

double PnpSolverNode::age(const std_msgs::msg::Header& header)
{
  return (get_clock()->now().nanoseconds() - stampNs(header)) * 1e-9;
}

bool PnpSolverNode::fresh(const std_msgs::msg::Header& header)
{
  const auto value = age(header);
  return value >= -0.1 && value <= max_age_;
}

void PnpSolverNode::onCameraInfo(const CameraInfo::ConstSharedPtr& message)
{
  try
  {
    const auto& m = *message;
    const auto& k = m.k;
    const auto size = m.d.size();
    if (!m.width || !m.height || m.header.frame_id.empty() ||
        !std::all_of(k.begin(), k.end(), [](double v) { return std::isfinite(v); }) ||
        !std::all_of(m.d.begin(), m.d.end(), [](double v) { return std::isfinite(v); }) ||
        k[0] <= 0 || k[4] <= 0 || std::abs(k[8] - 1) > 1e-9 ||
        std::abs(k[6]) > 1e-9 || std::abs(k[7]) > 1e-9 ||
        (size != 0 && size != 4 && size != 5 && size != 8 && size != 12 && size != 14))
      throw std::invalid_argument("CameraInfo 内参、尺寸或光学坐标系无效");
    if (m.distortion_model != "" && m.distortion_model != "plumb_bob" &&
        m.distortion_model != "rational_polynomial")
      throw std::invalid_argument("不支持此 CameraInfo 畸变模型");
    if (m.binning_x > 1 || m.binning_y > 1 || m.roi.x_offset || m.roi.y_offset ||
        (m.roi.width && m.roi.width != m.width) || (m.roi.height && m.roi.height != m.height))
      throw std::invalid_argument("当前仅支持无裁剪／无 binning 的原始彩色 CameraInfo");
    if (!camera_ || camera_->k != k || camera_->d != m.d || camera_->width != m.width ||
        camera_->height != m.height || camera_->header.frame_id != m.header.frame_id)
      filter_->reset();
    camera_ = m;
    std::copy(k.begin(), k.end(), camera_matrix_.val);
    distortion_ = m.d.empty() ? cv::Mat() : cv::Mat(m.d, true).reshape(1, 1);
  }
  catch (const std::exception& error)
  {
    camera_.reset();
    filter_->reset();
    if (last_header_) fail(*last_header_, error.what());
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
  }
}

PnpSolverNode::Observations PnpSolverNode::transform(const Observations& raw)
{
  auto output = raw;
  output.header.frame_id = target_frame_.empty() ? raw.header.frame_id : target_frame_;
  if (!raw.valid || output.header.frame_id == raw.header.frame_id) return output;
  try
  {
    const auto tf = tf_buffer_->lookupTransform(output.header.frame_id, raw.header.frame_id,
        rclcpp::Time(raw.header.stamp, get_clock()->get_clock_type()),
        rclcpp::Duration::from_seconds(tf_timeout_));
    for (auto& core : output.cores)
    {
      if (!core.valid) continue;
      geometry_msgs::msg::PoseStamped input, result;
      input.header = raw.header;
      input.pose = core.pose;
      tf2::doTransform(input, result, tf);
      auto& p = result.pose.position;
      auto& q = result.pose.orientation;
      const double length = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          !std::isfinite(length) || length < 1e-9)
        throw std::runtime_error("TF 生成无效位置或四元数");
      q.x /= length; q.y /= length; q.z /= length; q.w /= length;
      core.pose = result.pose;
    }
  }
  catch (const std::exception& error)
  {
    invalidate(output, std::string("TF 转换失败：") + error.what());
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", output.message.c_str());
  }
  return output;
}

void PnpSolverNode::publish(Observations raw, double processing_ms)
{
  auto output = transform(raw);
  if (!fresh(raw.header))
  {
    ready_ = false;
    invalidate(output, "观测已过期或时间异常");
    filter_->reset();
  }
  for (auto& core : output.cores)
    if (core.valid) core.pose = axisPose(core.pose, object_axis_);
  observation_pub_->publish(output);
  geometry_msgs::msg::PoseArray poses;
  poses.header = output.header;
  for (const auto& core : output.cores)
    if (core.valid) poses.poses.push_back(core.pose);
  pose_pub_->publish(poses);
  engineer_msg::msg::VisionFrame frame;
  frame.ready = ready_;
  frame.token = token_;
  frame.targets = poses;
  frame_pub_->publish(frame);
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  status.hardware_id = "keypoints_pnp_tf";
  status.level = output.valid ? status.OK : status.WARN;
  status.message = output.message;
  auto add = [&](const std::string& key, const std::string& value)
  {
    diagnostic_msgs::msg::KeyValue field;
    field.key = key; field.value = value; status.values.push_back(field);
  };
  add("valid_count", std::to_string(poses.poses.size()));
  add("identity", "per_frame_right_left");
  add("pnp_processing_ms", std::to_string(processing_ms));
  diagnostic_msgs::msg::DiagnosticArray diagnostics;
  diagnostics.header = output.header;
  diagnostics.status.push_back(status);
  status_pub_->publish(diagnostics);
}

void PnpSolverNode::fail(const std_msgs::msg::Header& header, const std::string& reason)
{
  Observations raw;
  raw.header = header;
  raw.message = reason;
  publish(raw);
}

void PnpSolverNode::onDetections(const Detections::ConstSharedPtr& message)
{
  if (message->token != token_)
  {
    token_ = message->token;
    filter_->reset();
  }
  const auto received = SteadyClock::now();
  const auto stamp = stampNs(message->header);
  if (last_header_ && (last_header_->frame_id != message->header.frame_id ||
      std::chrono::duration<double>(received - last_received_).count() > max_age_ ||
      stamp - last_stamp_ > max_age_ * 1e9)) filter_->reset();
  const auto previous_stamp = last_stamp_;
  last_header_ = message->header;
  last_received_ = received;
  last_stamp_ = stamp;
  expired_ = false;
  std::string reason;
  if (!message->valid) reason = "检测无效：" + message->message;
  else if (stamp <= 0 || message->header.frame_id.empty() || !fresh(message->header))
    reason = "关键点采集时间或坐标系无效／过期";
  else if (previous_stamp && stamp <= previous_stamp) reason = "关键点时间戳重复或倒退";
  else if (!camera_) reason = "等待有效 CameraInfo";
  else if (message->header.frame_id != camera_->header.frame_id ||
           message->image_width != camera_->width || message->image_height != camera_->height)
    reason = "关键点与 CameraInfo 的光学坐标系或尺寸不一致";
  ready_ = reason.empty();
  if (!reason.empty() || message->detections.empty())
  {
    filter_->reset();
    fail(message->header, reason.empty() ? "未检测到科技核心特征" : reason);
    return;
  }
  try
  {
    std::vector<Detection> detections;
    for (const auto& d : message->detections)
    {
      if (d.class_id > 1 || !std::isfinite(d.confidence) || d.confidence < 0 || d.confidence > 1 ||
          !std::all_of(d.bbox.begin(), d.bbox.end(), [](double v) { return std::isfinite(v); }) ||
          d.bbox[2] <= d.bbox[0] || d.bbox[3] <= d.bbox[1])
        throw std::invalid_argument("检测类别、置信度或边框无效");
      Detection detection;
      detection.class_id = d.class_id; detection.confidence = d.confidence; detection.bbox = d.bbox;
      for (size_t k = 0; k < d.keypoints.size(); ++k)
      {
        const auto& p = d.keypoints[k];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.confidence) ||
            p.confidence < 0 || p.confidence > 1) throw std::invalid_argument("关键点包含非法数值");
        detection.keypoints[k] = {{p.x, p.y}, p.confidence};
      }
      detections.push_back(detection);
    }
    const auto smoothed = filter_->update(detections);
    if (!smoothed)
    {
      fail(message->header, "关键点滤波窗口尚未就绪或有效点不足");
      return;
    }
    const auto groups = pairTargets(*smoothed, pair_iou_);
    Observations raw;
    raw.header = message->header;
    for (size_t index = 0; index < groups.size(); ++index)
    {
      if (groups[index].empty()) continue;
      const auto estimate = solver_->solve(groups[index], camera_matrix_, distortion_);
      engineer_msg::msg::CorePose core;
      core.candidate_index = index;
      core.valid = estimate.valid;
      core.message = estimate.message;
      core.visible_mask = estimate.visible_mask;
      core.point_count = estimate.point_count;
      core.inlier_count = estimate.inlier_count;
      core.reprojection_rmse = estimate.reprojection_rmse;
      if (core.valid) core.pose = toPose(estimate);
      raw.valid = raw.valid || core.valid;
      raw.cores.push_back(core);
    }
    raw.message = raw.valid ? "核心位姿有效" : "特征配对或 PnP 解算失败";
    publish(raw, std::chrono::duration<double, std::milli>(SteadyClock::now() - received).count());
  }
  catch (const std::exception& error)
  {
    filter_->reset();
    fail(message->header, std::string("PnP 输入／解算异常：") + error.what());
  }
}

void PnpSolverNode::watchdog()
{
  if (!last_header_ || expired_) return;
  if (std::chrono::duration<double>(SteadyClock::now() - last_received_).count() > max_age_ ||
      !fresh(*last_header_))
  {
    expired_ = true;
    filter_->reset();
    fail(*last_header_, "关键点断流或观测过期");
  }
}
}  // namespace pnp_solver
