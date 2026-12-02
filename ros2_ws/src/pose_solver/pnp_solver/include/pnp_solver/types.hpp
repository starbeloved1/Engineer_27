#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace pnp_solver
{
inline constexpr std::array<const char*, 12> kKeypointNames = {
    "TL", "TR", "BL", "BR", "ring", "light_BR", "light_TR",
    "shell_R", "shell_M", "shell_L", "light_TL", "light_BL"};

struct Keypoint
{
  cv::Point2d pixel;
  double confidence{0.0};
};

struct Detection
{
  int class_id{0};
  double confidence{0.0};
  std::array<double, 4> bbox{};
  std::array<Keypoint, 12> keypoints{};
};

struct TargetGroup
{
  std::optional<Detection> pillar;
  std::optional<Detection> exchange;
  bool empty() const { return !pillar && !exchange; }
};

struct SolverSettings
{
  int iterations{3000};
  double reprojection_error{3.5};
  double confidence{0.99};
  int min_inliers{4};
};

struct PoseEstimate
{
  bool valid{false};
  cv::Vec3d rvec{}, tvec_mm{};
  int point_count{0}, inlier_count{0};
  uint16_t visible_mask{0};
  double reprojection_rmse{0.0};
  std::string message;
};

using ObjectPoints = std::map<std::string, cv::Point3d>;
}  // namespace pnp_solver
