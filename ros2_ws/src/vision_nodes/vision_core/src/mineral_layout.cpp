#include "vision_core/mineral_layout.hpp"

namespace vision_core
{
Vec radial(int index)
{
  const double a = index * M_PI / 3.;
  return {std::cos(a), std::sin(a), 0};
}

Eigen::Isometry3d MineralLayout::modelPose(int index) const
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  const Vec out = station.linear() * radial(index);
  result.translation() = station.translation() + radius * out;
  result.linear().col(2) = -out;                    // 小头朝中心
  result.linear().col(0) = station.linear().col(2); // 预抓取位在相机一侧
  result.linear().col(1) = (-out).cross(result.linear().col(0));
  return result;
}

Eigen::Isometry3d MineralLayout::pose(int index, double weight) const
{
  auto result = modelPose(index);
  if (observed_positions[index])
    result.translation() += weight * (*observed_positions[index] - result.translation());
  if (observed_axes[index])
  {
    Vec z = observed_axes[index]->normalized();
    if (z.dot(result.linear().col(2)) < 0)
      z = -z;
    // Keep measured Z. Project the layout's approach axis to form a right-handed frame.
    const Vec model_x = result.linear().col(0);
    const Vec x = (model_x - z.dot(model_x) * z).normalized();
    result.linear().col(0) = x;
    result.linear().col(1) = z.cross(x);
    result.linear().col(2) = z;
  }
  return result;
}
} // namespace vision_core
