#include "engineer_mtc/pick/gripper_timing.hpp"
#include "engineer_mtc/pick/trajectory_time.hpp"
#include "engineer_mtc/pick/search_policy.hpp"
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

TEST(SearchPolicy, CountOnlyProductiveRounds)
{
  engineer_mtc::pick::SearchPolicy p;
  p.early = true;
  p.improvement = .02;
  p.minimum = 8;
  p.stagnation = 2;
  EXPECT_FALSE(p.observe(0, 3, 10.));
  EXPECT_FALSE(p.observe(3, 5, 9.9));
  EXPECT_FALSE(p.observe(5, 5, 9.9));
  EXPECT_EQ(p.effective, 2u);
  EXPECT_FALSE(p.observe(5, 7, 9.7));
  EXPECT_EQ(p.stalled, 0u);
  EXPECT_FALSE(p.observe(7, 8, 9.69));
  EXPECT_TRUE(p.observe(8, 9, 9.66));
  p.early = false;
  EXPECT_FALSE(p.observe(9, 10, 9.66));
}


TEST(PickTiming, SplitSegmentsAndSwitchModel)
{
  moveit_task_constructor_msgs::msg::Solution main, tail;
  auto add = [](auto &solution, const char *name, int seconds) {
    auto &t = solution.sub_trajectory.emplace_back().trajectory.joint_trajectory;
    t.joint_names.emplace_back(name);
    t.points.emplace_back().time_from_start.sec = seconds;
  };
  add(main, "gripper_state_joint", 1);
  add(main, "link_1_joint", 2);
  add(tail, "link_2_joint", 3);
  add(tail, "gripper_state_joint", 1);
  tail.sub_trajectory.emplace_back(); // scene-only attachment
  add(tail, "link_3_joint", 4);
  const auto times = engineer_mtc::pick::trajectoryTimes(main, tail);
  EXPECT_EQ(times[2], 3000000000LL);
  EXPECT_EQ(times[4], 4000000000LL);
  EXPECT_EQ(engineer_mtc::pick::durationNs(times), 11000000000LL);
  EXPECT_EQ(engineer_mtc::pick::durationNs(engineer_mtc::pick::executionTimes(times, true, 300000000)), 9300000000LL);
}

TEST(PickTiming, SynchronizedOpenAndImmediateClose)
{
  using namespace engineer_mtc::pick;
  moveit_task_constructor_msgs::msg::Solution pregrasp, grasp;
  auto &open = pregrasp.sub_trajectory.emplace_back();
  open.scene_diff.is_diff = true;
  open.trajectory.joint_trajectory.joint_names = {"gripper_state_joint"};
  open.trajectory.joint_trajectory.points.resize(2);
  auto &arm = pregrasp.sub_trajectory.emplace_back().trajectory.joint_trajectory;
  arm.joint_names = {"a", "b", "c", "d", "e", "f"};
  arm.points.resize(2);
  for (auto &p : arm.points)
  {
    p.positions.resize(6);
    p.velocities.resize(6);
    p.accelerations.resize(6);
  }
  arm.points.back().time_from_start.sec = 2;
  auto &close = grasp.sub_trajectory.emplace_back().trajectory.joint_trajectory;
  close.joint_names = {"gripper_state_joint"};
  close.points.resize(3);
  applyGripperTiming(pregrasp, grasp, true, 350000000);
  EXPECT_TRUE(pregrasp.sub_trajectory.front().scene_diff.is_diff);
  EXPECT_TRUE(pregrasp.sub_trajectory.front().trajectory.joint_trajectory.points.empty());
  EXPECT_EQ(pregrasp.sub_trajectory.back().execution_info.controller_names.size(), 2u);
  ASSERT_EQ(arm.joint_names.size(), 7u);
  for (const auto &p : arm.points)
  {
    EXPECT_DOUBLE_EQ(p.positions.back(), .01);
    EXPECT_EQ(p.velocities.size(), 7u);
    EXPECT_EQ(p.accelerations.size(), 7u);
  }
  EXPECT_EQ(arm.points.back().time_from_start.sec, 2);
  ASSERT_EQ(close.points.size(), 2u);
  EXPECT_DOUBLE_EQ(close.points.front().positions.at(0), 0.);
  EXPECT_DOUBLE_EQ(close.points.back().positions.at(0), 0.);
  EXPECT_EQ(close.points.back().time_from_start.nanosec, 350000000u);
  EXPECT_EQ(durationNs(executionTimes({1, 2, 3, 4, 5}, false, 350000000)), 350000011);
}
