#pragma once

#include "pnp_solver/types.hpp"

namespace pnp_solver
{
// 对应北理 double_detect.py，返回顺序为 right、left；单目标放入 right。
std::array<TargetGroup, 2> pairTargets(const std::vector<Detection>& detections,
                                      double iou_threshold);
}  // namespace pnp_solver
