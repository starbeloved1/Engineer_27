#include "icp_registration/icp_registration_node.hpp"

#include <algorithm>
#include <boost/asio/post.hpp>
#include <future>
#include <atomic>
#include <charconv>
#include <cmath>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace icp_registration
{
using namespace vision_core;
namespace
{
using ColorCloud = pcl::PointCloud<pcl::PointXYZRGB>;

using Clock = std::chrono::steady_clock;
double ms(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
struct RoiResult
{
  ColorCloud roi, target;
  RegistrationResult fit;
};

struct Capture
{
  uint64_t token = 0;
  size_t index = 0;
  unsigned samples = 0; // 0 = 单矿
};

Capture capture(const vision_msgs::msg::Detection2DArray &detections)
{
  if (detections.detections.empty())
    return {};
  std::string_view id = detections.detections.front().id;
  Capture result;
  const char *end = id.data() + id.size();
  if (id.substr(0, 7) == "layout:")
  {
    auto count = std::from_chars(id.data() + 7, end, result.samples);
    if (count.ec != std::errc{} || count.ptr == end || *count.ptr != ':' || result.samples == 0 ||
        result.samples > 100)
      return {};
    id.remove_prefix(count.ptr + 1 - id.data());
  }
  else if (id.substr(0, 7) == "locked:")
  {
    id.remove_prefix(7);
    if (id.find(':') != std::string_view::npos)
    {
      auto roi = std::from_chars(id.data(), end, result.index);
      if (roi.ec != std::errc{} || roi.ptr == end || *roi.ptr != ':')
        return {};
      id.remove_prefix(roi.ptr + 1 - id.data());
    }
  }
  else return {};
  auto token = std::from_chars(id.data(), end, result.token);
  if (token.ec != std::errc{} || token.ptr != end || !result.token) return {};
  return result;
}

template <class Cloud>
sensor_msgs::msg::PointCloud2 cloudMessage(const Cloud& cloud, const std_msgs::msg::Header& header)
{
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(cloud, message);
  message.header = header;
  return message;
}

// RGB 只用于显示；过滤和 ICP 始终使用 26 的 PointXYZ。
ColorCloud attachColors(const PointCloud& filtered, const PointCloud::Ptr& roi,
                        const ColorCloud& colors)
{
  ColorCloud output;
  if (filtered.empty() || roi->empty())
    return output;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(roi);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  for (const auto& point : filtered)
  {
    pcl::PointXYZRGB color;
    color.x = point.x;
    color.y = point.y;
    color.z = point.z;
    color.r = color.g = color.b = 180;
    if (tree.nearestKSearch(point, 1, indices, distances) > 0)
      color.rgba = colors[indices[0]].rgba;
    output.push_back(color);
  }
  return output;
}
} // namespace

IcpRegistrationNode::IcpRegistrationNode(const rclcpp::NodeOptions& options)
    : Node("icp_registration", options)
{
  const auto cloud_topic =
      declare_parameter<std::string>("pointcloud_topic", "/camera/camera/depth/color/points");
  const auto camera_topic =
      declare_parameter<std::string>("camera_info_topic", "/camera/camera/color/camera_info");
  const auto detection_topic =
      declare_parameter<std::string>("detection_topic", "/vision/yolo/detections");
  const auto source_topic =
      declare_parameter<std::string>("source_cloud_topic", "/vision/model_cloud");
  const auto roi_topic = declare_parameter<std::string>("roi_cloud_topic", "/vision/icp/roi_cloud");
  const auto target_topic =
      declare_parameter<std::string>("target_cloud_topic", "/vision/icp/target_cloud");
  const auto aligned_topic =
      declare_parameter<std::string>("aligned_cloud_topic", "/vision/icp/aligned_cloud");
  const auto raw_aligned_topic =
      declare_parameter<std::string>("raw_aligned_cloud_topic", "/vision/icp/raw_aligned_cloud");
  const auto pose_topic = declare_parameter<std::string>("pose_topic", "/vision/icp/object_poses");
  const auto raw_pose_topic =
      declare_parameter<std::string>("raw_pose_topic", "/vision/icp/raw_object_poses");
  const auto energy_xyz = declare_parameter<std::vector<double>>(
      "ply_to_energy_xyz", {.000734246038, -.001457943306, .004333127084});
  const auto energy_rpy = declare_parameter<std::vector<double>>(
      "ply_to_energy_rpy", {3.139041892859, -.000000116949, -.000003732359});
  if (energy_xyz.size() != 3 || energy_rpy.size() != 3 ||
      !std::all_of(energy_xyz.begin(), energy_xyz.end(), [](double v) { return std::isfinite(v); }) ||
      !std::all_of(energy_rpy.begin(), energy_rpy.end(), [](double v) { return std::isfinite(v); }))
    throw std::invalid_argument("ply_to_energy_xyz/rpy 须为三个有限数，单位 m/rad");
  // 配准和初值使用 PLY，布局求解及对外位姿使用 energy_link。
  ply_to_energy_.block<3, 3>(0, 0) =
      (Eigen::AngleAxisd(energy_rpy[2], Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(energy_rpy[1], Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(energy_rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix().cast<float>();
  ply_to_energy_.block<3, 1>(0, 3) =
      Eigen::Vector3d(energy_xyz[0], energy_xyz[1], energy_xyz[2]).cast<float>();
  target_frame_ = declare_parameter<std::string>("target_frame", "camera_link");
  max_data_age_ = declare_parameter<double>("max_data_age", 2.0);
  publish_tf_ = declare_parameter<bool>("publish_tf", true);
  log_debug_ = declare_parameter<bool>("log_debug", true);
  log_every_n_ = declare_parameter<int>("log_every_n", 10);
  const auto reliability = declare_parameter<std::string>("input_reliability", "reliable");
  if (reliability != "reliable" && reliability != "best_effort")
    throw std::invalid_argument("input_reliability 必须是 reliable 或 best_effort");
  auto parameter = [this](const char* name, auto& value)
  { value = declare_parameter<std::decay_t<decltype(value)>>(name, value); };
#define READ_CONFIG(field) parameter(#field, config_.field)
  READ_CONFIG(max_icp_iter);
  READ_CONFIG(voxel_size);
  READ_CONFIG(max_corr_dist);
  READ_CONFIG(min_points);
  READ_CONFIG(sor_mean_k);
  READ_CONFIG(sor_std_mul);
  READ_CONFIG(max_range);
  READ_CONFIG(bbox_shrink_ratio);
  READ_CONFIG(inlier_distance);
  READ_CONFIG(max_registration_rmse);
  READ_CONFIG(min_inlier_ratio);
  READ_CONFIG(min_axis_coverage);
  const int workers = declare_parameter<int>("icp_workers", 3);
  if (workers < 1 || workers > 8) throw std::invalid_argument("icp_workers 须在 1 到 8 之间");
  workers_ = workers;
  pool_ = std::make_unique<boost::asio::thread_pool>(workers_);
  READ_CONFIG(centroid_init);
  READ_CONFIG(flip_initial_direction);
  READ_CONFIG(use_prev_init);
#undef READ_CONFIG
  parameter("hexagon_nominal_radius", layout_.radius);
  parameter("hexagon_min_observations", layout_.minimum);
  parameter("layout_max_residual", layout_.residual);
  parameter("layout_max_axis_deg", layout_.axis_deg);
  parameter("layout_stability", layout_.stability);
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  if (declare_parameter<int>("hexagon_vertex_count", 6) != 6 || base_frame_.empty())
    throw std::invalid_argument("布局须为六矿，参考系不能为空");
  for (const auto value :
       {config_.voxel_size, config_.max_corr_dist, config_.sor_std_mul, config_.max_range,
        config_.bbox_shrink_ratio, config_.inlier_distance, config_.max_registration_rmse,
        config_.min_inlier_ratio, config_.min_axis_coverage,
        max_data_age_, layout_.radius, layout_.residual, layout_.axis_deg, layout_.stability})
    if (!std::isfinite(value) || value < 0)
      throw std::invalid_argument("配准与先验参数必须为有限非负值");
  if (config_.max_icp_iter <= 0 || config_.max_corr_dist <= 0 || config_.min_points < 3 ||
      config_.sor_mean_k < 0 || config_.bbox_shrink_ratio > 0.45 || config_.inlier_distance <= 0 ||
      config_.max_registration_rmse <= 0 || config_.max_registration_rmse > config_.inlier_distance ||
      config_.min_inlier_ratio > 1 || config_.min_axis_coverage > 1 ||
      max_data_age_ <= 0 || log_every_n_ < 0 || layout_.minimum < 3 || layout_.minimum > 6 ||
      layout_.residual <= 0 || layout_.stability <= 0 || layout_.axis_deg <= 0 || layout_.axis_deg >= 90)
    throw std::invalid_argument("迭代数、点数、距离、框收缩、分数、超时或六矿布局参数无效");
  position_weight_ = declare_parameter<double>("observed_position_weight", 1.);
  if (!(position_weight_ >= 0. && position_weight_ <= 1.))
    throw std::invalid_argument("observed_position_weight 必须在 [0,1]");
  health_pub_ = create_publisher<Health>("/vision/icp/health", 1);
  health_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {
    Health h;
    h.header.stamp = now();
    h.source = "icp";
    const double dt = ms(health_start_) / 1000.;
    health_start_ = Clock::now();
    auto age = [this](const auto& stamp) {
      return rclcpp::Time(stamp).nanoseconds() ? (now() - rclcpp::Time(stamp)).seconds() : -1.;
    };
    {
      std::lock_guard<std::mutex> lock(detections_mutex_);
      h.streams = {"cloud", "detections", "registration"};
      h.hz = {clouds_/dt, detections_count_/dt, outputs_/dt};
      h.age_seconds = {age(cloud_stamp_), detections_ ? age(detections_->header.stamp) : -1.,
                       age(output_stamp_)};
      clouds_ = detections_count_ = outputs_ = 0;
      if (models_.empty() || models_.front()->cloud().empty()) h.reason = "model";
      else if (camera_frame_.empty() || !(camera_k_(0,0)>0 && camera_k_(1,1)>0 && camera_k_(2,2)>0))
        h.reason = "intrinsics";
      else if (!fresh(cloud_stamp_) || h.age_seconds[0] == -1.) h.reason = "cloud";
      else if (!detections_ || !fresh(detections_->header.stamp) ||
               detections_->header.frame_id != camera_frame_) h.reason = "detections";
    }
    h.ready = h.reason.empty();
    h.tf_failures = tf_failures_;
    health_pub_->publish(h);
  });
  diagnostics_pub_ = create_publisher<Diagnostics>(pose_topic + "/diagnostics",
      rclcpp::QoS(1).reliable().transient_local());
  layout_pub_ = create_publisher<Layout>(pose_topic + "/layout", 1);
  frame_pub_ = create_publisher<engineer_msg::msg::VisionFrame>(pose_topic + "/session", 1);
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(pose_topic, 10);
  raw_pose_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(raw_pose_topic, 10);
  roi_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(roi_topic, 1);
  target_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(target_topic, 1);
  aligned_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(aligned_topic, 1);
  raw_aligned_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(raw_aligned_topic, 1);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  if (publish_tf_)
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  // 26 的输入策略：最新检测框 + 当前点云。
  // 处理跟不上采集时丢弃旧帧，避免旧点云累积增加端到端延迟。
  auto input_qos = rclcpp::QoS(1);
  if (reliability == "best_effort")
    input_qos.best_effort();
  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, input_qos,
      std::bind(&IcpRegistrationNode::receiveCloud, this, std::placeholders::_1));
  camera_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_topic, input_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message)
      {
        for (int i = 0; i < 9; ++i) camera_k_.val[i] = message->k[i];
        camera_frame_ = message->header.frame_id;
      });
  // 检测框独立调度，耗时的点云配准不阻塞接收最新框。
  detection_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions detection_options;
  detection_options.callback_group = detection_group_;
  detection_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detection_topic, rclcpp::QoS(1),
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr message)
      {
        std::lock_guard<std::mutex> lock(detections_mutex_);
        ++detections_count_;
        detections_ = message;
      }, detection_options);
  source_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      source_topic, 1,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message)
      {
        if (source_message_ && source_message_->width == message->width &&
            source_message_->height == message->height &&
            source_message_->fields == message->fields &&
            source_message_->is_bigendian == message->is_bigendian &&
            source_message_->point_step == message->point_step &&
            source_message_->row_step == message->row_step &&
            source_message_->data == message->data)
          return;
        PointCloud cloud;
        pcl::fromROSMsg(*message, cloud);
        const auto model = voxelDownsample(cloud, config_.voxel_size);
        models_.clear();
        for (size_t i=0; i<workers_; ++i)
          models_.push_back(std::make_unique<RegistrationModel>(model));
        last_transforms_.clear();
        window_.reset();
        source_message_ = message;
      });
  watchdog_ = create_wall_timer(std::chrono::milliseconds(100),
                                std::bind(&IcpRegistrationNode::checkTimeout, this));
  RCLCPP_INFO(get_logger(),
              "ICP target=%s, base=%s, inlier_distance=%.4fm, max_rmse=%.4fm, "
              "flip_initial_direction=%s",
              target_frame_.c_str(), base_frame_.c_str(), config_.inlier_distance, config_.max_registration_rmse,
              config_.flip_initial_direction ? "true" : "false");
}

bool IcpRegistrationNode::fresh(const builtin_interfaces::msg::Time& stamp) const
{
  const auto age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
  return age >= -0.1 && age <= max_data_age_;
}

void IcpRegistrationNode::publishEmpty(const std_msgs::msg::Header& header)
{
  geometry_msgs::msg::PoseArray poses;
  poses.header = header;
  pose_pub_->publish(poses);
  engineer_msg::msg::VisionFrame frame;
  frame.ready = ready_;
  frame.token = token_;
  frame.targets.header = header;
  frame.targets.header.frame_id = base_frame_;
  frame_pub_->publish(frame);
  raw_pose_pub_->publish(poses);
  roi_pub_->publish(cloudMessage(ColorCloud{}, header));
  target_pub_->publish(cloudMessage(ColorCloud{}, header));
  aligned_pub_->publish(cloudMessage(PointCloud{}, header));
  raw_aligned_pub_->publish(cloudMessage(PointCloud{}, header));
  output_active_ = false;
}

void IcpRegistrationNode::checkTimeout()
{
  if (!last_input_)
    return;
  const auto elapsed = (now() - *last_input_).seconds();
  if (elapsed >= 0 && elapsed <= max_data_age_)
    return;
  if (output_active_)
  {
    auto header = last_header_;
    ready_ = false;
    header.stamp = now();
    publishEmpty(header);
  }
  {
    std::lock_guard<std::mutex> lock(detections_mutex_);
    if (detections_ && !fresh(detections_->header.stamp))
      detections_.reset();
  }
  last_transforms_.clear();
  window_.reset();
  last_input_.reset();
}

void IcpRegistrationNode::processLayout(const geometry_msgs::msg::PoseArray& raw, unsigned samples,
                                        const Eigen::Isometry3d& to_base, const Projection& view,
                                        Diagnostics& diagnostics)
{
  diagnostics.layout_frame = base_frame_;
  diagnostics.observed_position_weight = position_weight_;
  std::vector<MineralObservation> observations;
  for (const auto& pose : raw.poses)
  {
    const Eigen::Matrix4d m = to_base.matrix() * transformFromPose(pose).cast<double>();
    diagnostics.raw_poses.push_back(poseFromTransform(m.cast<float>()));
    observations.push_back({m.block<3,1>(0,3), m.block<3,1>(0,2)});
  }
  LayoutDiagnostics report;
  auto fit = window_.push(observations, view, layout_, rclcpp::Time(raw.header.stamp).nanoseconds(), samples, &report);
  if (log_debug_ && log_every_n_ && ((frame_count_-1) % log_every_n_ == 0 || !fit || window_.size()==samples))
    RCLCPP_INFO(get_logger(),"layout observed=%zu samples=%zu/%u reason=%s radius=%.4f residual=%.4f axis=%.2f",
      observations.size(),window_.size(),samples,report.reason,fit?fit->radius:0.,fit?fit->error:0.,report.max_axis_deg);
  diagnostics.reason = report.reason;
  diagnostics.samples = window_.size();
  diagnostics.max_axis_deg = report.max_axis_deg;
  if (!fit) return;
  auto describe = [&](const MineralLayout& layout, auto& slots) {
    for (int i = 0; i < 6; ++i)
    {
      auto& slot = slots.emplace_back();
      slot.slot = i;
      slot.raw_index = layout.indices[i];
      slot.observed = layout.observed[i];
      slot.sample_count = layout.counts[i];
      slot.model = poseFromTransform(layout.modelPose(i).matrix().cast<float>());
      slot.output = poseFromTransform(layout.pose(i, position_weight_).matrix().cast<float>());
      if (slot.observed)
      {
        const auto& p = *layout.observed_positions[i];
        const auto& z = *layout.observed_axes[i];
        slot.observed_position.x = p.x();
        slot.observed_position.y = p.y();
        slot.observed_position.z = p.z();
        slot.observed_axis.x = z.x();
        slot.observed_axis.y = z.y();
        slot.observed_axis.z = z.z();
        slot.flipped = slot.raw_index >= 0 && observations.at(slot.raw_index).axis.dot(z) < 0;
      }
    }
  };
  describe(window_.last(), diagnostics.frame_slots);
  describe(*fit, diagnostics.fused_slots);
  diagnostics.layout_fitted = true;
  diagnostics.radius = fit->radius;
  diagnostics.fitting_error = fit->error;
  diagnostics.observed = fit->observed;
  Layout msg;
  msg.header = raw.header;
  msg.header.frame_id = base_frame_;
  msg.token = token_;
  msg.samples = window_.size();
  msg.valid = msg.samples == samples;
  msg.radius = fit->radius;
  msg.fitting_error = fit->error;
  msg.station_pose = poseFromTransform(fit->station.matrix().cast<float>());
  msg.observed = fit->observed;
  msg.observation_count = std::count(msg.observed.begin(),msg.observed.end(),true);
  for (int i=0;i<6;++i) msg.poses[i] = diagnostics.fused_slots[i].output;
  std::lock_guard<std::mutex> lock(detections_mutex_);
  if (detections_ && capture(*detections_).token==token_ && fresh(msg.header.stamp))
    layout_pub_->publish(msg);
}

void IcpRegistrationNode::receiveCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& message)
{
  ++clouds_;
  cloud_stamp_ = (message->data.empty() || message->header.frame_id.empty()) ?
      builtin_interfaces::msg::Time{} : message->header.stamp;
  auto header = message->header;
  if (!target_frame_.empty())
    header.frame_id = target_frame_;
  last_header_ = header;
  vision_msgs::msg::Detection2DArray::ConstSharedPtr detections;
  {
    std::lock_guard<std::mutex> lock(detections_mutex_);
    detections = detections_;
  }
  ready_ = false;
  const auto request = detections ? capture(*detections) : Capture{};
  const auto token = request.token;
  if (token != token_)
  {
    last_transforms_.clear();
    window_.reset();
    token_ = token;
    frame_count_=0;
  }
  // 空闲时仅保留检测／相机接收，不转换点云或运行 SOR、PCA、ICP。
  // 解锁后清除上轮输出；mode 2 的就绪独立于配准结果。
  if (!token)
  {
    if (output_active_ || last_input_) publishEmpty(header);
    last_input_.reset();
    return;
  }
  const auto frame_start = Clock::now();
  Diagnostics diagnostics;
  diagnostics.header = header;
  diagnostics.token = token;
  diagnostics.detections = detections->detections.size();
  diagnostics.samples_required = request.samples;
  diagnostics.reason = "ok";
  auto reportFrame = [&] {
    diagnostics.frame_ms = ms(frame_start);
    if (!diagnostics.raw_poses.empty() || diagnostics.reason == "ok")
    {
      ++outputs_;
      output_stamp_ = header.stamp;
    }
    diagnostics_pub_->publish(diagnostics);
  };
  auto failed = [&](const char* reason, const std::string& detail = {}) {
    diagnostics.reason = reason;
    diagnostics.detail = detail;
    reportFrame();
    publishEmpty(header);
  };
  if (!detections || models_.empty() || models_.front()->cloud().empty() || camera_k_(2, 2) == 0 ||
      !fresh(message->header.stamp) ||
      !fresh(detections->header.stamp))
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "配准输入不可用: detection=%d model=%d camera=%d cloud_age=%.3fs detection_age=%.3fs limit=%.3fs",
        static_cast<int>(!!detections), static_cast<int>(!models_.empty() && !models_.front()->cloud().empty()),
        static_cast<int>(camera_k_(2, 2) != 0),
        (now() - rclcpp::Time(message->header.stamp, get_clock()->get_clock_type())).seconds(),
        detections ? (now() - rclcpp::Time(detections->header.stamp, get_clock()->get_clock_type())).seconds() : -1.0,
        max_data_age_);
    failed("input", camera_k_(2, 2) == 0 ? "缺少相机内参" :
        models_.empty() || models_.front()->cloud().empty() ? "模型为空" : "点云或检测已过期");
    return;
  }
  ready_ = !camera_frame_.empty() && detections->header.frame_id == camera_frame_;
  if (detections->detections.empty())
  {
    ready_ = ready_ && tf_buffer_->canTransform(base_frame_, header.frame_id, header.stamp);
    publishEmpty(header);
    return;
  }
  // 完成布局后等待解锁，避免额外的多 ROI 拟合。每次采样必须来自新的点云。
  if (request.samples && window_.size() >= request.samples) return;
  if (token_ && rclcpp::Time(header.stamp) < rclcpp::Time(detections->detections.front().header.stamp))
    return;  // 已锁定，但这帧点云早于首次锁定图像。
  if (camera_frame_.empty() || detections->header.frame_id != camera_frame_)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                        "检测框与 CameraInfo 坐标系不一致或为空: detections=%s, camera=%s",
                        detections->header.frame_id.c_str(), camera_frame_.c_str());
    failed("frame_mismatch");
    return;
  }
  ++frame_count_;
  const bool log = log_debug_ && log_every_n_ > 0 && (frame_count_-1) % log_every_n_ == 0;
  const auto start = Clock::now();
  PointCloud input;
  pcl::fromROSMsg(*message, input);
  const bool has_color =
      std::any_of(message->fields.begin(), message->fields.end(),
                  [](const auto& field) { return field.name == "rgb" || field.name == "rgba"; });
  ColorCloud input_colors;
  if (has_color)
    pcl::fromROSMsg(*message, input_colors);
  PointCloud cloud;
  ColorCloud colors;
  for (size_t i = 0; i < input.size(); ++i)
  {
    const auto& p = input[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      continue;
    const double distance =
        std::sqrt(static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
                  static_cast<double>(p.z) * p.z);
    if (config_.max_range > 0 && distance > config_.max_range)
      continue;
    cloud.push_back(p);
    pcl::PointXYZRGB color;
    if (has_color)
      color = input_colors[i];
    else
    {
      color.x = p.x;
      color.y = p.y;
      color.z = p.z;
      color.r = color.g = color.b = 180;
    }
    colors.push_back(color);
  }
  Eigen::Matrix4f to_camera = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f to_target = Eigen::Matrix4f::Identity();
  try
  {
    if (camera_frame_ != message->header.frame_id)
    {
      const auto transform =
          tf_buffer_->lookupTransform(camera_frame_, message->header.frame_id,
                                      message->header.stamp, rclcpp::Duration::from_seconds(0.1));
      to_camera = tf2::transformToEigen(transform).matrix().cast<float>();
    }
    if (!target_frame_.empty() && target_frame_ != message->header.frame_id)
    {
      const auto transform =
          tf_buffer_->lookupTransform(target_frame_, message->header.frame_id,
                                      message->header.stamp, rclcpp::Duration::from_seconds(0.1));
      to_target = tf2::transformToEigen(transform).matrix().cast<float>();
    }
  }
  catch (const tf2::TransformException& error)
  {
    ++tf_failures_;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "投影或输出坐标系 TF 不可用: %s",
                         error.what());
    failed("projection_tf", error.what());
    return;
  }
  // 投影使用 CameraInfo 所属光学坐标系；框内取点仍保留输入 XYZ，随后统一转到 target_frame。
  // RGB 纹理和 align_depth 不意味着原始点云 XYZ 已在彩色坐标系。
  const double conversion = ms(start);
  PointCloud projection_cloud;
  if (!cloud.empty())
    pcl::transformPointCloud(cloud, projection_cloud, to_camera);
  const auto uv = projectPoints(projection_cloud, camera_k_);
  ColorCloud roi_all, target_all;
  PointCloud raw_aligned_all, aligned_all;
  geometry_msgs::msg::PoseArray raw_poses, poses;
  std::vector<geometry_msgs::msg::TransformStamped> object_transforms;
  raw_poses.header = poses.header = header;
  engineer_msg::msg::VisionFrame frame;
  // 只有锁框后的数组下标能跨帧使用。未配准过的框没有初值。
  const bool reuse = token_ && config_.use_prev_init;
  if (reuse)
    last_transforms_.resize(detections->detections.size());
  const double projection = ms(start) - conversion;
  const size_t count = request.samples ? detections->detections.size() : 1;
  diagnostics.conversion_ms = conversion;
  diagnostics.projection_ms = projection;
  if (request.index >= detections->detections.size())
  {
    failed("index");
    return;
  }
  // Preallocate before dispatch. Each worker writes only its own ROI.
  diagnostics.rois.resize(count);
  std::vector<RoiResult> results(count);
  std::atomic_size_t next{0};
  auto process = [&](size_t worker, size_t index, RoiResult &output)
  {
    auto& row = diagnostics.rois[index - request.index];
    row.roi_id = index;
    row.reason = "invalid_box";
    const auto begin = Clock::now();
    const auto &bbox = detections->detections[index].bbox;
    const double cx = bbox.center.position.x, cy = bbox.center.position.y;
    const double w = bbox.size_x * (1.0 - 2.0 * config_.bbox_shrink_ratio);
    const double h = bbox.size_y * (1.0 - 2.0 * config_.bbox_shrink_ratio);
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h) || w <= 0 ||
        h <= 0)
      return;
    auto roi = std::make_shared<PointCloud>();
    ColorCloud roi_colors;
    for (size_t i = 0; i < uv.size(); ++i)
      if (std::isfinite(uv[i].x) && std::isfinite(uv[i].y) && uv[i].x >= cx - w / 2 &&
          uv[i].x <= cx + w / 2 && uv[i].y >= cy - h / 2 && uv[i].y <= cy + h / 2)
      {
        roi->push_back(cloud[i]);
        roi_colors.push_back(colors[i]);
      }
    if (!roi_colors.empty())
      pcl::transformPointCloud(roi_colors, output.roi, to_target);
    const double extract = ms(begin);
    size_t sor_size = 0;
    double filter = 0;
    if (roi->size() >= static_cast<size_t>(config_.min_points))
    {
      auto target = removeOutliers(*roi, config_.sor_mean_k, config_.sor_std_mul);
      sor_size = target->size();
      target = voxelDownsample(*target, config_.voxel_size);
      auto target_colors = attachColors(*target, roi, roi_colors);
      if (!target_colors.empty())
        pcl::transformPointCloud(target_colors, output.target, to_target);
      filter = ms(begin) - extract;
      if (target->size() >= static_cast<size_t>(config_.min_points))
      {
        pcl::transformPointCloud(*target, *target, to_target);
        const auto previous = reuse ? last_transforms_[index] : std::nullopt;
        output.fit = models_[worker]->registerClouds(target, config_, previous);
      }
    }
    const auto &r = output.fit;
    row.raw_points = roi->size();
    row.sor_points = sor_size;
    row.voxel_points = output.target.size();
    row.initialization = r.attempts ? r.initialization : "insufficient";
    row.attempts = r.attempts;
    row.iterations = r.iterations;
    row.converged = r.converged;
    row.accepted = r.accepted;
    row.rmse = r.rmse;
    row.capped_rmse = r.capped_rmse;
    row.inlier_ratio = r.inlier_ratio;
    row.axis_coverage = r.axis_coverage;
    row.extract_ms = extract;
    row.filter_ms = filter;
    row.pca_ms = r.pca_ms;
    row.icp_ms = r.icp_ms;
    row.total_ms = ms(begin);
    if (r.accepted) row.reason = "ok";
    else if (!r.attempts) row.reason = "points";
    else if (!r.converged) row.reason = "convergence";
    else if (!std::isfinite(r.rmse)) row.reason = "no_inliers";
    else if (r.rmse > config_.max_registration_rmse) row.reason = "rmse";
    else if (r.inlier_ratio < config_.min_inlier_ratio) row.reason = "inliers";
    else row.reason = "coverage";
    if (log)
      RCLCPP_INFO(get_logger(),
                  "ROI[%zu] %zu -> SOR %zu -> voxel %zu init=%s attempts=%d iter=%d converged=%d "
                  "rmse=%.3fmm inliers=%.3f coverage=%.3f capped=%.3fmm accepted=%d "
                  "ms(extract/filter/pca/icp/total)=%.2f/%.2f/%.2f/%.2f/%.2f",
                  index, roi->size(), sor_size, output.target.size(),
                  r.attempts ? r.initialization : "insufficient", r.attempts, r.iterations, r.converged,
                  r.rmse * 1000, r.inlier_ratio, r.axis_coverage, r.capped_rmse * 1000, r.accepted,
                  extract, filter, r.pca_ms, r.icp_ms, ms(begin));
  };
  // 每个工作任务独占搜索索引，返回前等齐所有任务，避免跨帧引用。
  std::vector<std::future<void>> jobs;
  for (size_t worker = 0; worker < std::min(count, workers_); ++worker)
  {
    auto job = std::make_shared<std::packaged_task<void()>>(
        [&, worker]
        {
          for (size_t i; (i = next.fetch_add(1)) < count;)
          {
            {
              std::lock_guard<std::mutex> lock(detections_mutex_);
              if (!detections_ || capture(*detections_).token != token)
                return;
            }
            process(worker, request.index + i, results[i]);
          }
        });
    jobs.push_back(job->get_future());
    boost::asio::post(*pool_, [job] { (*job)(); });
  }
  diagnostics.workers = jobs.size();
  for (auto &job : jobs)
    job.wait();
  try
  {
    for (auto &job : jobs)
      job.get();
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(get_logger(), "ROI 计算失败: %s", e.what());
    ready_ = false;
    window_.reset();
    last_transforms_.clear();
    failed("worker", e.what());
    return;
  }
  if (!fresh(header.stamp))
  {
    ready_ = false;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "配准结果过旧，耗时 %.1f ms", ms(start));
    window_.reset();
    last_transforms_.clear();
    failed("stale");
    return;
  }
  last_input_ = now();
  for (size_t i = 0; i < count; ++i)
  {
    const auto index = request.index + i;
    const auto &result = results[i].fit;
    roi_all += results[i].roi;
    target_all += results[i].target;
    if (!result.accepted) {
      if(reuse) last_transforms_[index].reset();
      continue;
    }
    const auto raw_pose = poseFromTransform(result.transform);
    raw_poses.poses.push_back(poseFromTransform(result.transform * ply_to_energy_));

    PointCloud aligned;
    pcl::transformPointCloud(models_.front()->cloud(), aligned, result.transform);
    raw_aligned_all += aligned;

    if (reuse) last_transforms_[index] = result.transform;
    frame.roi_ids.push_back(index);
    // 独立位姿沿用轴向规范化，布局拟合使用未经规范化的原始观测。
    const auto axis_pose = zAxisPose(raw_pose);
    const auto energy_pose =
        poseFromTransform(transformFromPose(axis_pose) * ply_to_energy_);
    poses.poses.push_back(energy_pose);
    pcl::transformPointCloud(models_.front()->cloud(), aligned, transformFromPose(axis_pose));
    aligned_all += aligned;
    if (tf_broadcaster_)
    {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = header;
      transform.child_frame_id = "object_" + std::to_string(index);
      transform.transform.translation.x = energy_pose.position.x;
      transform.transform.translation.y = energy_pose.position.y;
      transform.transform.translation.z = energy_pose.position.z;
      transform.transform.rotation = energy_pose.orientation;
      object_transforms.push_back(transform);
    }
  }
  // 配准期间若已解锁或切换采集代次，丢弃正在计算的旧结果。
  bool capture_changed;
  {
    std::lock_guard<std::mutex> lock(detections_mutex_);
    capture_changed = !detections_ || capture(*detections_).token != token;
  }
  if (capture_changed)
  {
    ready_ = false;
    last_transforms_.clear();
    window_.reset();
    last_input_.reset();
    token_ = 0;  // 清空消息必须表示解锁，不能继续携带已结束的代次。
    publishEmpty(header);
    return;
  }
  if (tf_broadcaster_ && !object_transforms.empty())
    tf_broadcaster_->sendTransform(object_transforms);
  roi_pub_->publish(cloudMessage(roi_all, header));
  target_pub_->publish(cloudMessage(target_all, header));
  raw_aligned_pub_->publish(cloudMessage(raw_aligned_all, header));
  aligned_pub_->publish(cloudMessage(aligned_all, header));
  raw_pose_pub_->publish(raw_poses);
  pose_pub_->publish(poses);
  // 调试输出不依赖手眼 TF。业务输出严格使用采集时刻，不能回退到最新 TF。
  frame.token = token_;
  frame.targets.header = header;
  frame.targets.header.frame_id = base_frame_;
  try
  {
    // 动态关节 TF 可能晚于点云到达。纯相机调试没有基座链时不阻塞。
    const bool connected =
        token_ || tf_buffer_->canTransform(base_frame_, header.frame_id, tf2::TimePointZero);
    const auto to_base = tf2::transformToEigen(tf_buffer_->lookupTransform(
        base_frame_, header.frame_id, header.stamp, rclcpp::Duration::from_seconds(connected ? .1 : 0.)));
    if (request.samples)
    {
      // 复用投影时的光学系变换，避免额外查询手眼 TF。
      const Eigen::Isometry3d camera_from_target((to_camera * to_target.inverse()).cast<double>());
      const auto layout_start = Clock::now();
      processLayout(raw_poses, request.samples, to_base,
                    {camera_from_target * to_base.inverse(), camera_k_(0, 0), camera_k_(1, 1)}, diagnostics);
      diagnostics.layout_ms = ms(layout_start);
      if (log)
        RCLCPP_INFO(get_logger(), "layout_ms=%.2f", ms(layout_start));
      frame.roi_ids.clear(); // 多矿只发送就绪心跳，位姿由布局消息承载。
    }
    else
    {
      if (poses.poses.empty()) diagnostics.reason = "registration";
      for (const auto &pose : poses.poses)
        frame.targets.poses.push_back(
            poseFromTransform((to_base.matrix() * transformFromPose(pose).cast<double>()).cast<float>()));
    }
    frame.ready = ready_;
  }
  catch (const tf2::TransformException &error)
  {
    ++tf_failures_;
    diagnostics.reason = "base_tf";
    diagnostics.detail = error.what();
    frame.roi_ids.clear();
    ready_ = false;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "取矿业务 TF 不可用: %s", error.what());
  }
  {
    std::lock_guard<std::mutex> lock(detections_mutex_);
    if (!detections_ || capture(*detections_).token != token)
      return;
    reportFrame();
    frame_pub_->publish(frame);
  }
  if(log) RCLCPP_INFO(get_logger(),"ROI=%zu workers=%zu conversion_ms=%.2f projection_ms=%.2f frame_ms=%.2f", count,jobs.size(),conversion,projection,ms(start));
  output_active_ = !roi_all.empty() || !target_all.empty() || !poses.poses.empty();
}
} // namespace icp_registration
