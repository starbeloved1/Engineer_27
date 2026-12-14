#pragma once

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose.hpp>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <optional>
#include <limits>
#include <pcl/kdtree/kdtree_flann.h>
#include <string>
#include <vector>

namespace vision_core
{
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

// 默认值来自 26 target_detection/config/vision_params.yaml，距离均为 m。
struct RegistrationConfig
{
  int max_icp_iter{120}, min_points{80}, sor_mean_k{20};
  double voxel_size{0.006}, max_corr_dist{1.0}, sor_std_mul{2.0};
  double max_range{1.5}, bbox_shrink_ratio{0.0};
  double inlier_distance{.012}, max_registration_rmse{.007};
  double min_inlier_ratio{.55}, min_axis_coverage{.5};
  bool centroid_init{true}, use_prev_init{true};
  bool flip_initial_direction{false};  // 回退初值绕模型 X 轴翻转 180 度，交换 Z 轴两端
};

struct RegistrationResult
{
  Eigen::Matrix4f transform{Eigen::Matrix4f::Identity()};
  double rmse{std::numeric_limits<double>::infinity()}, inlier_ratio{0}, axis_coverage{0};
  double capped_rmse{std::numeric_limits<double>::infinity()};
  const char* initialization{"centroid"};
  int iterations{0}, attempts{0};
  double pca_ms{0}, icp_ms{0};
  bool converged{false}, accepted{false};
};

PointCloud::Ptr voxelDownsample(const PointCloud& cloud, double leaf_size);
PointCloud::Ptr removeOutliers(const PointCloud& cloud, int mean_k, double std_mul);
PointCloud::Ptr loadModel(const std::string& path, double scale, int sample_points,
                          double voxel_size);
std::vector<cv::Point2f> projectPoints(const PointCloud& cloud, const cv::Matx33d& camera_matrix);
// 模型只在 CAD 更新时重建。各工作任务共享只读模型点云，分别持有搜索索引。
class RegistrationModel
{
public:
  explicit RegistrationModel(PointCloud::ConstPtr model);
  RegistrationResult registerClouds(const PointCloud::ConstPtr& target,
                                    const RegistrationConfig& config,
                                    const std::optional<Eigen::Matrix4f>& previous = std::nullopt) const;
  const PointCloud& cloud() const { return *model_; }

private:
  RegistrationResult runIcp(const PointCloud::ConstPtr& target, const RegistrationConfig& config,
                            const std::optional<Eigen::Matrix4f>& initial = std::nullopt) const;
  int bin(float z) const;
  PointCloud::ConstPtr model_;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree_;
  float z_min_{}, z_span_{};
  size_t occupied_{};
};

geometry_msgs::msg::Pose poseFromTransform(const Eigen::Matrix4f& transform);
Eigen::Matrix4f transformFromPose(const geometry_msgs::msg::Pose& pose);
geometry_msgs::msg::Pose zAxisPose(const geometry_msgs::msg::Pose& pose);
}  // namespace vision_core
