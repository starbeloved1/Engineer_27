#pragma once
#include <engineer_msg/msg/vision_frame.hpp>

#include "pnp_solver/keypoint_filter.hpp"
#include "pnp_solver/pnp_solver.hpp"
#include <chrono>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <engineer_msg/msg/core_pose_array.hpp>
#include <engineer_msg/msg/pose_detection_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace pnp_solver
{
class PnpSolverNode : public rclcpp::Node
{
public:
  explicit PnpSolverNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  using Observations = engineer_msg::msg::CorePoseArray;
  using Detections = engineer_msg::msg::PoseDetectionArray;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using SteadyClock = std::chrono::steady_clock;
  void onCameraInfo(const CameraInfo::ConstSharedPtr& message);
  void onDetections(const Detections::ConstSharedPtr& message);
  void watchdog();
  double age(const std_msgs::msg::Header& header);
  bool fresh(const std_msgs::msg::Header& header);
  void fail(const std_msgs::msg::Header& header, const std::string& reason);
  void publish(Observations raw, double processing_ms = 0.0);
  Observations transform(const Observations& raw);

  std::unique_ptr<PnpSolver> solver_;
  std::unique_ptr<KeypointFilter> filter_;
  std::optional<CameraInfo> camera_;
  cv::Matx33d camera_matrix_;
  cv::Mat distortion_;
  cv::Vec3d object_axis_;
  double max_age_, pair_iou_, tf_timeout_;
  std::string target_frame_;
  std::optional<std_msgs::msg::Header> last_header_;
  int64_t last_stamp_{0};
  SteadyClock::time_point last_received_;
  bool expired_{true};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<Observations>::SharedPtr observation_pub_;
  uint64_t token_{0};
  bool ready_{false};
  rclcpp::Publisher<engineer_msg::msg::VisionFrame>::SharedPtr frame_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Detections>::SharedPtr detection_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace pnp_solver
