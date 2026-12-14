#include <gtest/gtest.h>
#include "engineer_mtc/pick/continuity.hpp"
#include "engineer_mtc/pick/grasp_candidates.hpp"

namespace engineer_mtc::pick
{
TEST(PickContinuity, RawStepsBeforeTiming)
{
  std::vector<JointStep> steps(30);
  for (auto &s : steps)
    s.distance = 1;
  steps.back().distance = 2.18;
  steps.back().degrees = 3.58;
  EXPECT_NE(discontinuity(steps, 1.5, 10).find("relative"), std::string::npos);
  EXPECT_TRUE(discontinuity(steps, 2.5, 10).empty());
  for (double degrees : {171., 101., 166.})
  {
    steps.back().degrees = degrees;
    EXPECT_NE(discontinuity(steps, 2.5, 10).find("absolute"), std::string::npos);
  }
  const double q = 179 * M_PI / 180;
  EXPECT_NEAR(angularStep(q, -q, true), 2., 1e-8);
  EXPECT_NEAR(angularStep(q, -q, false), 358., 1e-8);
}

TEST(PickDirections, SevenAnglesPreserveMineralAndTcp)
{
  Settings cfg{};
  cfg.half_angle = 30;
  cfg.angle_step = 10;
  cfg.pregrasp_distance = .12;
  cfg.approach_axis = Eigen::Vector3d::UnitX();
  cfg.object_to_tcp.setIdentity();
  cfg.motion.robot.tip_to_tcp.setIdentity();
  cfg.motion.robot.tip_to_tcp.translation().x() = .12;
  for (double sign : {-1., 1.})
  {
    auto object = Eigen::Isometry3d::Identity();
    object.translation().x() = sign * .5;
    object.rotate(Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitX()));
    const auto candidates = directions(cfg, object, true);
    ASSERT_EQ(candidates.size(), 7u);
    const double expected[] = {0, 10, -10, 20, -20, 30, -30};
    for (size_t i = 0; i < candidates.size(); ++i)
    {
      const auto &t = candidates[i].targets;
      EXPECT_DOUBLE_EQ(candidates[i].degrees, expected[i]);
      EXPECT_TRUE(t.object_base.isApprox(object));
      EXPECT_TRUE(t.grasp_tcp_base.linear().col(2).isApprox(object.linear().col(2)));
      const auto p = t.pregrasp_tip_base * cfg.motion.robot.tip_to_tcp;
      Eigen::Vector3d d = t.grasp_tcp_base.translation() - p.translation();
      EXPECT_NEAR(d.norm(), .12, 1e-9);
      EXPECT_NEAR(d.dot(object.linear().col(2)), 0, 1e-9);
      EXPECT_GT(sign * d.x(), 0.);
      EXPECT_TRUE(d.normalized().isApprox(t.grasp_tcp_base.linear().col(0)));
    }
    const auto single = directions(cfg, object, false);
    ASSERT_EQ(single.size(), 1u);
    EXPECT_TRUE(single[0].targets.grasp_tcp_base.isApprox(object));
  }
}
} // namespace engineer_mtc::pick
