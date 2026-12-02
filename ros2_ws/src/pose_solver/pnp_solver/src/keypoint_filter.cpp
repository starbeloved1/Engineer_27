// C++ port of BIT_RM_eng_vision/pnp_solver_pkg/filter.py (MIT).
// Copyright (c) 2026 zz, lsq.
#include "pnp_solver/keypoint_filter.hpp"
#include <cmath>
#include <stdexcept>

namespace pnp_solver
{
KeypointFilter::KeypointFilter(size_t window_size, size_t min_points)
  : window_size_(window_size), min_points_(min_points)
{
  if (!window_size_ || !min_points_) throw std::invalid_argument("滤波窗口与点数必须大于零");
}

std::optional<std::vector<Detection>> KeypointFilter::update(const std::vector<Detection>& detections)
{
  std::map<Key, cv::Point2d> current;
  std::vector<std::pair<int, size_t>> instances;
  std::array<size_t, 2> counts{};
  for (const auto& detection : detections)
  {
    if (detection.class_id < 0 || detection.class_id > 1)
      throw std::invalid_argument("未知检测类别");
    const auto instance = counts[detection.class_id]++;
    instances.emplace_back(detection.class_id, instance);
    const size_t begin = detection.class_id == 0 ? 0 : 5;
    const size_t end = detection.class_id == 0 ? 5 : 12;
    for (size_t k = begin; k < end; ++k)
    {
      const auto& point = detection.keypoints[k];
      if (point.confidence > 0 && std::isfinite(point.confidence) &&
          std::isfinite(point.pixel.x) && std::isfinite(point.pixel.y))
        current[{detection.class_id, instance, k}] = point.pixel;
    }
  }
  // 保留开源的预热和逐点就绪规则；节点在无目标、失效或断流时额外 reset。
  if (current.size() < min_points_) return std::nullopt;
  for (const auto& [key, pixel] : current)
  {
    auto& buffer = buffers_[key];
    buffer.push_back(pixel);
    if (buffer.size() > window_size_) buffer.pop_front();
  }
  for (auto it = buffers_.begin(); it != buffers_.end();)
    if (!current.count(it->first)) it = buffers_.erase(it);
    else ++it;

  std::map<Key, cv::Point2d> smoothed;
  for (const auto& [key, pixel] : current)
  {
    (void)pixel;
    const auto& buffer = buffers_.at(key);
    if (buffer.size() < window_size_) continue;
    cv::Point2d sum{};
    for (const auto& value : buffer) sum += value;
    smoothed[key] = sum * (1.0 / buffer.size());
  }
  if (smoothed.size() < min_points_) return std::nullopt;
  auto output = detections;
  for (size_t i = 0; i < output.size(); ++i)
    for (size_t k = 0; k < 12; ++k)
    {
      const auto point = smoothed.find({instances[i].first, instances[i].second, k});
      if (point != smoothed.end()) output[i].keypoints[k].pixel = point->second;
    }
  return output;
}
}  // namespace pnp_solver
