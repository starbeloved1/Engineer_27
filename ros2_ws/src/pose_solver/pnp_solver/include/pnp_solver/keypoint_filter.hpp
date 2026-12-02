#pragma once

#include "pnp_solver/types.hpp"
#include <deque>
#include <tuple>

namespace pnp_solver
{
// 移植北理 filter.py：按类别、类内实例序号和关键点名称维护滑动窗口。
class KeypointFilter
{
public:
  KeypointFilter(size_t window_size, size_t min_points);
  std::optional<std::vector<Detection>> update(const std::vector<Detection>& detections);
  void reset() { buffers_.clear(); }

private:
  using Key = std::tuple<int, size_t, size_t>;
  size_t window_size_, min_points_;
  std::map<Key, std::deque<cv::Point2d>> buffers_;
};
}  // namespace pnp_solver
