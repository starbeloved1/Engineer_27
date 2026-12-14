#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace engineer_mtc::pick
{
struct JointStep
{
  double distance = 0, degrees = 0;
  std::string joint;
  double from = 0, to = 0;
};

inline double angularStep(double from, double to, bool continuous)
{
  return std::abs(continuous ? std::remainder(to - from, 2 * M_PI) : to - from) * 180 / M_PI;
}

// 相对阈值作用于整组关节的相邻状态距离，绝对阈值逐轴计算。
inline std::string discontinuity(const std::vector<JointStep> &steps, double factor, double limit)
{
  if (steps.empty())
    return "empty path";
  double mean = 0;
  for (const auto &s : steps)
    mean += s.distance / steps.size();
  for (size_t i = 0; i < steps.size(); ++i)
  {
    const auto &s = steps[i];
    const double ratio = mean > 0 ? s.distance / mean : 0;
    if (!std::isfinite(s.distance) || !std::isfinite(s.degrees) || s.degrees > limit || ratio > factor)
      return std::string(s.degrees > limit ? "absolute" : "relative") +
             " jump step=" + std::to_string(i + 1) + " " + s.joint + " rad=" + std::to_string(s.from) +
             "->" + std::to_string(s.to) + " degrees=" + std::to_string(s.degrees) +
             " ratio=" + std::to_string(ratio);
  }
  return {};
}
} // namespace engineer_mtc::pick
