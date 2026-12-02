// C++ port of BIT_RM_eng_vision/pnp_solver_pkg/{keypoint_mapping,pnp_solver}.py (MIT).
// Copyright (c) 2026 zz, lsq.
#include "pnp_solver/pnp_solver.hpp"
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace pnp_solver
{
ObjectPoints loadObjectPoints(const std::string& path)
{
  const auto config = YAML::LoadFile(path);
  const auto units = config["units"].as<std::string>();
  if (units != "mm" && units != "m") throw std::invalid_argument("核心几何单位须为 mm 或 m");
  const double scale = units == "m" ? 1000.0 : 1.0;
  const auto points = config["points"];
  if (!points.IsMap() || points.size() != 11) throw std::invalid_argument("核心几何须提供 11 个点");
  ObjectPoints output;
  for (size_t i = 0; i < 12; ++i)
  {
    if (i == 4) continue;  // ring 不参与原开源 PnP。
    const auto values = points[kKeypointNames[i]].as<std::vector<double>>();
    if (values.size() != 3 || !std::isfinite(values[0]) ||
        !std::isfinite(values[1]) || !std::isfinite(values[2]))
      throw std::invalid_argument("核心三维点必须为三个有限数");
    output[kKeypointNames[i]] = {values[0] * scale, values[1] * scale, values[2] * scale};
  }
  return output;
}

PnpSolver::PnpSolver(ObjectPoints points_mm, SolverSettings settings)
  : points_mm_(std::move(points_mm)), settings_(settings)
{
  if (settings_.iterations <= 0 || settings_.min_inliers < 4 ||
      !std::isfinite(settings_.reprojection_error) || settings_.reprojection_error <= 0 ||
      !std::isfinite(settings_.confidence) || settings_.confidence <= 0 || settings_.confidence >= 1)
    throw std::invalid_argument("PnP 参数无效");
}

PoseEstimate PnpSolver::solve(const TargetGroup& group, const cv::Matx33d& matrix,
                             const cv::Mat& distortion) const
{
  PoseEstimate result;
  std::vector<cv::Point2d> image;
  std::vector<cv::Point3d> objects;
  auto append = [&](const std::optional<Detection>& detection, const std::vector<size_t>& order)
  {
    if (!detection) return;
    for (const auto i : order)
    {
      const auto& point = detection->keypoints[i];
      if (point.confidence <= 0 || !std::isfinite(point.confidence) ||
          !std::isfinite(point.pixel.x) || !std::isfinite(point.pixel.y)) continue;
      image.push_back(point.pixel);
      objects.push_back(points_mm_.at(kKeypointNames[i]));
      result.visible_mask |= uint16_t(1u << i);  // 适配本项目已有 12 点位图接口。
    }
  };
  append(group.pillar, {0, 1, 2, 3});
  append(group.exchange, {9, 8, 7, 10, 11, 6, 5});  // 与原 Python 映射插入顺序相同。
  result.point_count = static_cast<int>(image.size());
  if (image.size() < 4)
  {
    result.message = "有效关键点不足 4 个";
    return result;
  }
  try
  {
    cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F), tvec = cv::Mat::zeros(3, 1, CV_64F), inliers;
    const bool ok = cv::solvePnPRansac(objects, image, matrix, distortion, rvec, tvec, true,
        settings_.iterations, static_cast<float>(settings_.reprojection_error), settings_.confidence,
        inliers, cv::SOLVEPNP_SQPNP);
    if (!ok || inliers.rows < settings_.min_inliers)
    {
      result.message = "PnP 解算失败或内点不足";
      return result;
    }
    std::vector<cv::Point3d> object_inliers;
    std::vector<cv::Point2d> image_inliers;
    for (int i = 0; i < inliers.rows; ++i)
    {
      const auto index = inliers.at<int>(i);
      object_inliers.push_back(objects.at(index));
      image_inliers.push_back(image.at(index));
    }
    cv::solvePnPRefineLM(object_inliers, image_inliers, matrix, distortion, rvec, tvec,
                         cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 100, 1e-8));
    if (!cv::checkRange(rvec) || !cv::checkRange(tvec))
    {
      result.message = "PnP 输出非有限数";
      return result;
    }
    for (int i = 0; i < 3; ++i)
    {
      result.rvec[i] = rvec.at<double>(i);
      result.tvec_mm[i] = tvec.at<double>(i);
    }
    std::vector<cv::Point2d> projected;
    cv::projectPoints(object_inliers, rvec, tvec, matrix, distortion, projected);
    double squared_error = 0.0;
    for (size_t i = 0; i < projected.size(); ++i)
    {
      const auto error = projected[i] - image_inliers[i];
      squared_error += error.dot(error);
    }
    result.inlier_count = inliers.rows;
    result.reprojection_rmse = std::sqrt(squared_error / projected.size());
    result.valid = true;
  }
  catch (const cv::Exception& error)
  {
    result.message = std::string("OpenCV PnP 失败：") + error.what();
  }
  return result;
}
}  // namespace pnp_solver
