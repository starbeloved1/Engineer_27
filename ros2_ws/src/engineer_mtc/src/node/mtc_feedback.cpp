#include "engineer_mtc/node/mtc_feedback.hpp"
#include <visualization_msgs/msg/marker.hpp>

namespace engineer_mtc
{
namespace
{
using visualization_msgs::msg::Marker;
constexpr char marker_namespace[] = "task_targets";

geometry_msgs::msg::Point point(const Eigen::Vector3d &position)
{
  geometry_msgs::msg::Point result;
  result.x = position.x();
  result.y = position.y();
  result.z = position.z();
  return result;
}

Marker marker(const std::string &frame, int id, int type)
{
  Marker result;
  result.header.frame_id = frame;
  // These targets are already expressed in the planning frame. A zero stamp
  // lets a late RViz subscriber resolve the frame with its current TF buffer.
  result.ns = marker_namespace;
  result.id = id;
  result.type = type;
  result.pose.orientation.w = 1.0;
  result.color.a = 1.0;
  return result;
}

Marker axes(const std::string &frame, int id, const Eigen::Isometry3d &pose)
{
  auto result = marker(frame, id, Marker::LINE_LIST);
  result.pose = transformPose(pose);
  result.scale.x = .003;
  for (int axis = 0; axis < 3; ++axis)
  {
    std_msgs::msg::ColorRGBA color;
    color.r = axis == 0 ? 1.0 : .12;
    color.g = axis == 1 ? 1.0 : .12;
    color.b = axis == 2 ? 1.0 : .12;
    color.a = 1.0;
    result.points.emplace_back();
    result.points.push_back(point(.035 * Eigen::Vector3d::Unit(axis)));
    result.colors.insert(result.colors.end(), 2, color);
  }
  return result;
}

Marker label(const std::string &frame, int id, const Eigen::Vector3d &position, const char *text)
{
  auto result = marker(frame, id, Marker::TEXT_VIEW_FACING);
  result.pose.position = point(position + .047 * Eigen::Vector3d::UnitZ());
  result.scale.z = .026;
  result.color.r = result.color.g = result.color.b = 1.0;
  result.text = text;
  return result;
}
} // namespace

void MtcFeedback::setStatus(uint8_t phase, uint8_t stage, const std::string &detail)
{
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    runtime_.status_.phase = phase;
    runtime_.status_.stage = stage;
    runtime_.status_.message = detail;
  }
  if (phase == Status::CANCELED)
    clearPreview();
  publishStatus();
  RCLCPP_INFO(node_.get_logger(), "task stage=%u phase=%u: %s", stage, phase, detail.c_str());
}

void MtcFeedback::publishStatus()
{
  Status m;
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    runtime_.status_.header.stamp = node_.now();
    runtime_.status_.header.frame_id = runtime_.robot_.base_frame;
    m = runtime_.status_;
  }
  runtime_.status_pub_->publish(m);
  std_msgs::msg::UInt8 stage;
  stage.data = m.stage;
  runtime_.stage_pub_->publish(stage);
}

void MtcFeedback::publishTargets(const GraspTargets &targets,
                                 const builtin_interfaces::msg::Time &stamp)
{
  geometry_msgs::msg::PoseStamped m;
  m.header.frame_id = runtime_.robot_.base_frame;
  m.header.stamp = stamp;
  m.pose = transformPose(targets.object_base);
  runtime_.object_pub_->publish(m);
  m.pose = transformPose(targets.grasp_tcp_base);
  runtime_.grasp_pub_->publish(m);
  m.pose = transformPose(targets.pregrasp_tip_base);
  runtime_.pregrasp_pub_->publish(m);
}

void MtcFeedback::clearLayout()
{
  auto clear = marker(runtime_.robot_.base_frame, 0, Marker::ARROW);
  clear.action = Marker::DELETEALL;
  visualization_msgs::msg::MarkerArray display;
  display.markers.push_back(clear);
  runtime_.layout_pub_->publish(display);
}

void MtcFeedback::publishLayout(const engineer_msg::msg::MineralLayout &layout)
{
  visualization_msgs::msg::MarkerArray display;
  const auto &frame = layout.header.frame_id;
  auto center = poseTransform(layout.station_pose);
  display.markers.push_back(axes(frame, 0, center));
  for (int i=0;i<6;++i)
  {
    const auto pose = poseTransform(layout.poses[i]);
    auto arrow = marker(frame, 1+i, Marker::ARROW);
    arrow.points = {point(pose.translation()), point(pose.translation()+.06*pose.linear().col(2))};
    arrow.scale.x = .009;
    arrow.scale.y = .019;
    arrow.scale.z = .022;
    arrow.color.g = layout.observed[i] ? 1.f : .5f;
    arrow.color.r = layout.observed[i] ? .1f : 1.f;
    auto text = label(frame,7+i,pose.translation(),std::to_string(i).c_str());
    text.color = arrow.color;
    display.markers.push_back(arrow);
    display.markers.push_back(text);
  }
  runtime_.layout_pub_->publish(display);
}

void MtcFeedback::publishPreview(const Eigen::Isometry3d &start, const Eigen::Isometry3d &end,
                                 TaskKind kind)
{
  const bool place = kind == TaskKind::Place;
  const bool exchange = kind == TaskKind::Exchange;
  const auto &frame = runtime_.robot_.base_frame;
  visualization_msgs::msg::MarkerArray preview;
  preview.markers.push_back(axes(frame, 0, start));
  preview.markers.push_back(axes(frame, 1, end));
  preview.markers.push_back(label(frame, 2, start.translation(),
                                  place      ? "Pre-storage"
                                  : exchange ? "Exchange pregrasp"
                                             : "Pregrasp"));
  preview.markers.push_back(label(frame, 3, end.translation(),
                                  place      ? "Storage"
                                  : exchange ? "Pillar grip"
                                             : "Grasp"));
  auto arrow = marker(frame, 4, Marker::ARROW);
  arrow.points = {point(start.translation()), point(end.translation())};
  arrow.scale.x = .004;
  arrow.scale.y = .010;
  arrow.scale.z = .015;
  arrow.color.r = place ? .25 : 1.0;
  arrow.color.g = place ? .85 : .60;
  arrow.color.b = place ? 1.0 : .15;
  preview.markers.push_back(std::move(arrow));
  runtime_.preview_pub_->publish(preview);
}

void MtcFeedback::publishObjectTarget(const geometry_msgs::msg::PoseStamped &target)
{
  runtime_.object_pub_->publish(target);
  clearPreview();
  const auto pose = poseTransform(target.pose);
  visualization_msgs::msg::MarkerArray preview;
  preview.markers.push_back(axes(target.header.frame_id, 0, pose));
  preview.markers.push_back(label(target.header.frame_id, 2, pose.translation(), "Target"));
  runtime_.preview_pub_->publish(preview);
}

void MtcFeedback::clearPreview()
{
  auto clear = marker(runtime_.robot_.base_frame, 0, Marker::ARROW);
  clear.action = Marker::DELETEALL;
  visualization_msgs::msg::MarkerArray preview;
  preview.markers.push_back(std::move(clear));
  runtime_.preview_pub_->publish(preview);
}

void MtcFeedback::publishTrajectory(const moveit_msgs::msg::DisplayTrajectory &trajectory)
{
  runtime_.display_pub_->publish(trajectory);
}

} // namespace engineer_mtc
