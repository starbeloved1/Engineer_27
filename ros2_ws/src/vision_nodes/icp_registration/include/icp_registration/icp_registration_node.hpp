#pragma once
#include <engineer_msg/msg/vision_health.hpp>
#include <engineer_msg/msg/icp_diagnostics.hpp>
#include <engineer_msg/msg/vision_frame.hpp>

#include "vision_core/mineral_layout.hpp"
#include <engineer_msg/msg/mineral_layout.hpp>
#include "vision_core/registration.hpp"
#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <mutex>
#include <boost/asio/thread_pool.hpp>

namespace icp_registration
{
using vision_core::PointCloud;
using Diagnostics = engineer_msg::msg::IcpDiagnostics;
using Layout = engineer_msg::msg::MineralLayout;
using vision_core::RegistrationConfig;
class IcpRegistrationNode : public rclcpp::Node
{
 public:
  explicit IcpRegistrationNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  rclcpp::CallbackGroup::SharedPtr detectionGroup() const { return detection_group_; }

 private:
  void receiveCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& message);
  void publishEmpty(const std_msgs::msg::Header& header);
  void checkTimeout();
  bool fresh(const builtin_interfaces::msg::Time& stamp) const;
  RegistrationConfig config_;
  void processLayout(const geometry_msgs::msg::PoseArray& raw, unsigned samples,
                     const Eigen::Isometry3d& to_base, const vision_core::Projection& view,
                     Diagnostics& diagnostics);
  vision_core::LayoutWindow window_;
  vision_core::LayoutSettings layout_;
  std::string base_frame_;
  using Health = engineer_msg::msg::VisionHealth;
  rclcpp::Publisher<Health>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr health_timer_;
  std::chrono::steady_clock::time_point health_start_ = std::chrono::steady_clock::now();
  builtin_interfaces::msg::Time cloud_stamp_, output_stamp_;
  uint64_t clouds_ = 0, detections_count_ = 0, outputs_ = 0, tf_failures_ = 0;
  double position_weight_ = 1.;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<Layout>::SharedPtr layout_pub_;
  std::string target_frame_, camera_frame_;
  double max_data_age_{2.0};
  bool publish_tf_{true}, log_debug_{true};
  int log_every_n_{10};
  size_t frame_count_{0};
  bool output_active_{false};
  std_msgs::msg::Header last_header_;
  std::optional<rclcpp::Time> last_input_;
  cv::Matx33d camera_k_{cv::Matx33d::zeros()};
  vision_msgs::msg::Detection2DArray::ConstSharedPtr detections_;
  std::mutex detections_mutex_;
  rclcpp::CallbackGroup::SharedPtr detection_group_;
  std::vector<std::unique_ptr<vision_core::RegistrationModel>> models_;
  std::unique_ptr<boost::asio::thread_pool> pool_;
  size_t workers_{1};
  sensor_msgs::msg::PointCloud2::ConstSharedPtr source_message_;
  Eigen::Matrix4f ply_to_energy_{Eigen::Matrix4f::Identity()};
  std::vector<std::optional<Eigen::Matrix4f>> last_transforms_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_, source_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr roi_pub_, target_pub_, aligned_pub_,
      raw_aligned_pub_;
  uint64_t token_{0};
  bool ready_{false};
  rclcpp::Publisher<engineer_msg::msg::VisionFrame>::SharedPtr frame_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_pub_, raw_pose_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
}  // namespace icp_registration
