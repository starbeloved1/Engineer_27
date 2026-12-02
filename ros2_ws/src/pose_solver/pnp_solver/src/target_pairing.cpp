// C++ port of BIT_RM_eng_vision/pnp_solver_pkg/double_detect.py (MIT).
// Copyright (c) 2026 zz, lsq.
#include "pnp_solver/target_pairing.hpp"
#include <algorithm>

namespace pnp_solver
{
namespace
{
double bboxIou(const Detection& a, const Detection& b)
{
  const double w = std::max(0.0, std::min(a.bbox[2], b.bbox[2]) - std::max(a.bbox[0], b.bbox[0]));
  const double h = std::max(0.0, std::min(a.bbox[3], b.bbox[3]) - std::max(a.bbox[1], b.bbox[1]));
  const double intersection = w * h;
  const double sum = (a.bbox[2] - a.bbox[0]) * (a.bbox[3] - a.bbox[1]) +
                     (b.bbox[2] - b.bbox[0]) * (b.bbox[3] - b.bbox[1]) - intersection;
  return sum > 0 ? intersection / sum : 0.0;
}

bool sameGroup(const Detection& pillar, const Detection& exchange, double threshold)
{
  // 对应原 light_BL.x < pillar.TL.x 且 light_BR.x > pillar.TR.x。
  const bool between = exchange.keypoints[11].pixel.x < pillar.keypoints[0].pixel.x &&
                       exchange.keypoints[5].pixel.x > pillar.keypoints[1].pixel.x;
  return bboxIou(pillar, exchange) > threshold || between;
}

double centerX(const TargetGroup& group)
{
  double sum = 0.0, count = 0.0;
  for (const auto* feature : {&group.pillar, &group.exchange})
    if (*feature)
    {
      sum += ((*feature)->bbox[0] + (*feature)->bbox[2]) / 2;
      ++count;
    }
  return count ? sum / count : 0.0;
}
}  // namespace

std::array<TargetGroup, 2> pairTargets(const std::vector<Detection>& detections, double threshold)
{
  std::vector<Detection> p, e;
  for (const auto& detection : detections)
    (detection.class_id == 0 ? p : e).push_back(detection);
  std::array<TargetGroup, 2> groups{};
  const auto np = p.size(), ne = e.size();
  auto matches = [&](size_t i, size_t j) { return sameGroup(p[i], e[j], threshold); };
  if (np == 2 && ne == 2)
  {
    if (matches(0, 0) && matches(1, 1)) groups = {{{p[0], e[0]}, {p[1], e[1]}}};
    else if (matches(0, 1) && matches(1, 0)) groups = {{{p[0], e[1]}, {p[1], e[0]}}};
  }
  else if (np == 2 && ne == 1)
  {
    if (matches(0, 0)) groups = {{{p[0], e[0]}, {p[1], std::nullopt}}};
    else if (matches(1, 0)) groups = {{{p[1], e[0]}, {p[0], std::nullopt}}};
  }
  else if (np == 1 && ne == 2)
  {
    if (matches(0, 0)) groups = {{{p[0], e[0]}, {std::nullopt, e[1]}}};
    else if (matches(0, 1)) groups = {{{p[0], e[1]}, {std::nullopt, e[0]}}};
  }
  else if (np == 1 && ne == 1)
  {
    if (matches(0, 0)) groups[0] = {p[0], e[0]};
    else groups = {{{p[0], std::nullopt}, {std::nullopt, e[0]}}};
  }
  else if (np == 2) groups = {{{p[0], std::nullopt}, {p[1], std::nullopt}}};
  else if (ne == 2) groups = {{{std::nullopt, e[0]}, {std::nullopt, e[1]}}};
  else if (np == 1) groups[0] = {p[0], std::nullopt};
  else if (ne == 1) groups[0] = {std::nullopt, e[0]};

  if (groups[0].empty() && !groups[1].empty()) std::swap(groups[0], groups[1]);
  // 开源按 x 升序得到 left/right 后返回 right/left，相等时第二组为 right。
  if (!groups[0].empty() && !groups[1].empty() && centerX(groups[0]) <= centerX(groups[1]))
    std::swap(groups[0], groups[1]);
  return groups;
}
}  // namespace pnp_solver
