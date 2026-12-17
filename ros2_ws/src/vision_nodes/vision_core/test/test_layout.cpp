#include "vision_core/mineral_layout.hpp"
#include <gtest/gtest.h>
#include <algorithm>

using namespace vision_core;

namespace
{
const Projection view{Eigen::Isometry3d::Identity(), 530, 535};
MineralLayout model(double roll = 0)
{
  MineralLayout m;
  m.station.translation() = Vec(.02, .01, .65);
  m.station.linear() =
      (Eigen::AngleAxisd(roll, Vec::UnitZ()) * Eigen::AngleAxisd(.47, Vec::UnitY()) *
       Eigen::AngleAxisd(-M_PI / 2, Vec::UnitZ()))
          .matrix();
  m.radius = .115;
  return m;
}

std::vector<MineralObservation> observe(const MineralLayout& m, int mask)
{
  std::vector<MineralObservation> out;
  for (int i = 5; i >= 0; --i)
    if (mask & (1 << i))
    {
      auto p = m.pose(i);
      out.push_back({p.translation(), (i % 2 ? 1 : -1) * p.linear().col(2)});
    }
  return out;
}
} // namespace

TEST(Layout, AllVisibleSubsetsAndReversedAxes)
{
  const auto m = model();
  for (int mask = 0; mask < 64; ++mask)
  {
    auto obs = observe(m, mask);
    auto fit = estimateLayout(obs, view, {});
    if (obs.size() < 3)
    {
      EXPECT_FALSE(fit);
      continue;
    }
    ASSERT_TRUE(fit) << mask;
    EXPECT_NEAR(fit->radius, m.radius, 1e-8);
    for (int i = 0; i < 6; ++i)
    {
      EXPECT_TRUE(fit->pose(i).matrix().isApprox(m.pose(i).matrix(), 1e-7)) << mask;
      EXPECT_EQ(fit->observed[i], bool(mask & (1 << i)));
    }
  }
}

TEST(Layout, FixedRadiusAndOutlier)
{
  const auto m = model();
  auto obs = observe(m, 46);
  obs.push_back({Vec(1, 2, 3), Vec::UnitX()});
  LayoutSettings settings;
  settings.radius = m.radius;
  obs[0].position.x() += .003;
  auto fit = estimateLayout(obs, view, settings);
  ASSERT_TRUE(fit);
  EXPECT_DOUBLE_EQ(fit->radius, m.radius);
  EXPECT_LT((fit->station.translation() - m.station.translation()).norm(), .003);
  settings.radius = .3;
  EXPECT_FALSE(estimateLayout(obs, view, settings));
}

TEST(Layout, StableWindowAndMovingHand)
{
  LayoutWindow w;
  const auto m = model();
  auto obs = observe(m, 46);
  auto other = m;
  other.station.translation().x() += .04;
  ASSERT_TRUE(w.push(observe(other, 46), view, {}, 1, 5));
  ASSERT_TRUE(w.push(obs, view, {}, 2, 5));
  EXPECT_EQ(w.size(), 1u);
  EXPECT_FALSE(w.push(obs, view, {}, 2, 5));
  auto moved = view;
  moved.camera_from_base.linear() = Eigen::AngleAxisd(1.2, Vec::UnitZ()).matrix();
  for (int i = 3; i <= 6; ++i)
  {
    std::rotate(obs.begin(), obs.begin() + 1, obs.end());
    auto fit = w.push(obs, moved, {}, i, 5);
    ASSERT_TRUE(fit);
    EXPECT_TRUE(fit->station.matrix().isApprox(m.station.matrix(), 1e-7));
  }
  EXPECT_EQ(w.size(), 5u);
  w.reset();
  EXPECT_EQ(w.size(), 0u);
}

TEST(Layout, RejectAmbiguousTopAndCollinear)
{
  auto m = model();
  m.station.linear() = Eigen::AngleAxisd(-M_PI / 3, Vec::UnitZ()).matrix();
  auto camera = view;
  camera.fy = camera.fx;
  EXPECT_FALSE(estimateLayout(observe(m, 63), camera, {}));
  auto obs = observe(m, 15);
  for (auto& o : obs)
    o.position = Vec(0, 0, .5);
  EXPECT_FALSE(estimateLayout(obs, view, {}));
}

TEST(Layout, PositionWeightDoesNotChangeNumberingOrAxis)
{
  auto obs = observe(model(), 0b100111);
  obs[1].position += Vec(.003, .002, 0);
  LayoutWindow window;
  ASSERT_TRUE(window.push(obs, view, {}, 1, 2));
  auto fit = window.push(obs, view, {}, 2, 2);
  ASSERT_TRUE(fit);
  for (int i = 0; i < 6; ++i)
  {
    const auto id = window.last().indices[i];
    EXPECT_EQ(fit->counts[i], id < 0 ? 0u : 2u);
    const Vec ideal = fit->modelPose(i).translation();
    const Vec observed = id < 0 ? ideal : obs.at(id).position;
    EXPECT_TRUE(fit->pose(i, 0.).translation().isApprox(ideal));
    EXPECT_TRUE(fit->pose(i, .25).translation().isApprox(.75 * ideal + .25 * observed));
    EXPECT_TRUE(fit->pose(i).translation().isApprox(observed));
    EXPECT_TRUE(fit->pose(i, 0.).linear().isApprox(fit->pose(i).linear()));
  }
}
