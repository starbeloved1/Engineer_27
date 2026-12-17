#include "vision_core/mineral_layout.hpp"
#include <Eigen/SVD>
#include <algorithm>
#include <limits>

namespace vision_core
{
namespace
{
using Matrix = Eigen::Matrix3d;
Matrix rotation(const Matrix& m)
{
  Eigen::JacobiSVD<Matrix> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Matrix u = svd.matrixU();
  const Matrix v = svd.matrixV();
  if (u.determinant() * v.determinant() < 0)
    u.col(2) *= -1;
  return u * v.transpose();
}

// 消除六次旋转和镜像等价解。先投影中心，再按图像上方夹角选 0 号。
bool number(MineralLayout& fit, const Projection& view)
{
  const Vec center = view.camera_from_base * fit.station.translation();
  if (center.z() <= 0 || !center.allFinite())
    return false;
  const Vec normal = view.camera_from_base.linear() * fit.station.linear().col(2);
  const double facing = center.normalized().dot(normal);
  if (std::abs(facing) < .1)
    return false;
  int top = 0;
  double best = 10, second = 10;
  for (int i = 0; i < 6; ++i)
  {
    const Vec p = view.camera_from_base * fit.modelPose(i).translation();
    if (p.z() <= 0)
      return false;
    const auto d = (p.hnormalized() - center.hnormalized()).eval();
    const double angle = std::abs(std::atan2(view.fx * d.x(), -view.fy * d.y()));
    if (angle < best)
    {
      second = best;
      best = angle;
      top = i;
    }
    else
      second = std::min(angle, second);
  }
  if (second - best < 3 * M_PI / 180.)
    return false;
  const int sign = facing > 0 ? 1 : -1;
  const auto old = fit;
  for (int i = 0; i < 6; ++i)
  {
    fit.indices[i] = old.indices[(top + sign * i + 6) % 6];
    fit.counts[i] = old.counts[(top + sign * i + 6) % 6];
    fit.observed[i] = old.observed[(top + sign * i + 6) % 6];
    fit.observed_positions[i] = old.observed_positions[(top + sign * i + 6) % 6];
    fit.observed_axes[i] = old.observed_axes[(top + sign * i + 6) % 6];
  }
  fit.station.linear().col(0) = old.station.linear() * radial(top);
  fit.station.linear().col(2) = sign * old.station.linear().col(2);
  fit.station.linear().col(1) = fit.station.linear().col(2).cross(fit.station.linear().col(0));
  return true;
}

double distance(const MineralLayout& a, const MineralLayout& b)
{
  double worst = 0;
  for (int i = 0; i < 6; ++i)
    worst = std::max(worst, (a.modelPose(i).translation() - b.modelPose(i).translation()).norm());
  return worst;
}
} // namespace

std::optional<MineralLayout> estimateLayout(const std::vector<MineralObservation>& obs,
                                            const Projection& view, const LayoutSettings& cfg, LayoutDiagnostics* report)
{
  if (report) *report = {};
  // 限制异常检测数量，避免组合爆炸。按内点数从多到少尝试。
  const int n = static_cast<int>(obs.size());
  if (report && n < cfg.minimum) report->reason = "too_few_observations";
  if (cfg.minimum < 3 || cfg.minimum > 6 || n > 8 || n < cfg.minimum || !std::isfinite(view.fx) ||
      !std::isfinite(view.fy) || view.fx <= 0 || view.fy <= 0)
    return {};
  if(report) report->reason="radius_or_position";
  const double angle = cfg.axis_deg * M_PI / 180.;
  std::array<int, 6> ids{}, slots{};
  for (int count = std::min(6, n); count >= cfg.minimum; --count)
  {
    std::vector<std::pair<double, MineralLayout>> fits;
    auto evaluate = [&]
    {
      Vec p = Vec::Zero(), q = Vec::Zero();
      for (int i = 0; i < count; ++i)
      {
        p += obs[ids[i]].position;
        q += radial(slots[i]);
      }
      p /= count;
      q /= count;
      Matrix cross = Matrix::Zero();
      double norm = 0;
      for (int i = 0; i < count; ++i)
      {
        const Vec v = radial(slots[i]) - q;
        cross += (obs[ids[i]].position - p) * v.transpose();
        norm += v.squaredNorm();
      }
      MineralLayout fit;
      fit.station.linear() = rotation(cross);
      const double scale = (fit.station.linear().transpose() * cross).trace() / norm;
      fit.radius = cfg.radius > 0 ? cfg.radius : scale;
      if (fit.radius <= 2 * cfg.residual || !std::isfinite(fit.radius))
        return;
      fit.station.translation() = p - fit.radius * fit.station.linear() * q;
      double score = 0;
      for (int i = 0; i < count; ++i)
      {
        const auto& a = obs[ids[i]];
        const auto slot = fit.modelPose(slots[i]);
        const double e = (slot.translation() - a.position).norm();
        const double theta =
            std::acos(std::min(1., std::abs(slot.linear().col(2).dot(a.axis.normalized()))));
        if (e > cfg.residual) return;
        fit.max_axis_deg = std::max(fit.max_axis_deg, theta * 180. / M_PI);
        if (theta > angle)
        {
          if (report && (!report->max_axis_deg || fit.max_axis_deg < report->max_axis_deg))
            *report = {"axis", fit.max_axis_deg};
          return;
        }
        fit.indices[slots[i]] = ids[i];
        fit.counts[slots[i]] = 1;
        fit.observed[slots[i]] = true;
        fit.observed_positions[slots[i]] = a.position;
        Vec axis = a.axis.normalized();
        if (axis.dot(slot.linear().col(2)) < 0)
          axis = -axis;
        fit.observed_axes[slots[i]] = axis;
        fit.error += e * e;
        score += e * e / (cfg.residual * cfg.residual) + theta * theta / (angle * angle);
      }
      fit.error = std::sqrt(fit.error / count);
      fits.emplace_back(score / count, fit);
    };
    // 将首个观测固定在标准槽 0，第二个槽编号小于第三个，去掉等价排列。
    auto visit = [&](auto&& self, int i, int begin, int used) -> void
    {
      if (i == count)
      {
        evaluate();
        return;
      }
      for (int k = begin; k <= n - count + i; ++k)
      {
        if (!obs[k].position.allFinite() || !obs[k].axis.allFinite() || obs[k].axis.norm() < 1e-6)
          continue;
        ids[i] = k;
        for (int s = 0; s < (i ? 6 : 1); ++s)
        {
          if ((used & (1 << s)) || (i == 2 && slots[1] > s))
            continue;
          if (i)
          {
            const double r =
                (obs[k].position - obs[ids[0]].position).norm() / (radial(s) - radial(0)).norm();
            if (i == 1 && r < cfg.residual)
              continue;
            if (i >= 2)
            {
              const double r1 = (obs[ids[1]].position - obs[ids[0]].position).norm() /
                                (radial(slots[1]) - radial(0)).norm();
              if (std::abs(r - r1) > 4 * cfg.residual)
                continue;
            }
          }
          slots[i] = s;
          self(self, i + 1, k + 1, used | (1 << s));
        }
      }
    };
    visit(visit, 0, 0, 0);
    if (fits.empty())
      continue;
    std::sort(fits.begin(), fits.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    auto& best = fits.front();
    if (report) report->reason = "ambiguous_layout";
    if (!number(best.second, view))
      return {};
    for (size_t j = 1; j < fits.size() && fits[j].first <= best.first + .05; ++j)
      if (!number(fits[j].second, view) || distance(best.second, fits[j].second) > cfg.stability)
        return {};
    if (report) *report = {"ok", best.second.max_axis_deg};
    return best.second;
  }
  return {};
}

std::optional<MineralLayout> LayoutWindow::push(const std::vector<MineralObservation>& obs,
                                                const Projection& view, const LayoutSettings& cfg,
                                                int64_t stamp, size_t required, LayoutDiagnostics* report)
{
  if (report) report->reason = "duplicate_or_complete";
  if (stamp <= stamp_ || !required || frames_.size() >= required)
    return {};
  stamp_ = stamp;
  if (!view_)
    view_ = view;
  const auto fit = estimateLayout(obs, *view_, cfg, report);
  if (!fit)
  {
    frames_.clear();
    return {};
  }
  if (std::any_of(frames_.begin(), frames_.end(),
                  [&](const auto& f) { return distance(f, *fit) > cfg.stability; }))
  {
    if (report) report->reason = "unstable";
    frames_.clear();
  }
  frames_.push_back(*fit);
  MineralLayout fused;
  Matrix sum = Matrix::Zero();
  std::array<Vec, 6> position_sum;
  for (auto& p : position_sum) p.setZero();
  std::array<size_t, 6> position_count{};
  std::array<Vec, 6> axis_sum;
  for (auto& axis : axis_sum) axis.setZero();
  for (const auto& f : frames_)
  {
    fused.radius += f.radius;
    fused.error += f.error * f.error;
    fused.station.translation() += f.station.translation();
    sum += f.station.linear();
    for (int i = 0; i < 6; ++i)
    {
      fused.observed[i] |= f.observed[i];
      if (f.observed_positions[i])
      {
        position_sum[i] += *f.observed_positions[i];
        ++position_count[i];
      }
      if (f.observed_axes[i])
      {
        Vec axis = f.observed_axes[i]->normalized();
        if (axis.dot(axis_sum[i]) < 0)
          axis = -axis;
        axis_sum[i] += axis;
      }
    }
  }
  fused.radius /= size();
  fused.error = std::sqrt(fused.error / size());
  fused.station.translation() /= size();
  fused.station.linear() = rotation(sum);
  for (int i = 0; i < 6; ++i)
  {
    fused.counts[i] = position_count[i];
    if (position_count[i])
      fused.observed_positions[i] = position_sum[i] / position_count[i];
    if (axis_sum[i].squaredNorm() > 1e-12)
      fused.observed_axes[i] = axis_sum[i].normalized();
  }
  return fused;
}
} // namespace vision_core
