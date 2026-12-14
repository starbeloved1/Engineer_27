#include "vision_core/registration.hpp"
#include <gtest/gtest.h>
#include <algorithm>

using namespace vision_core;

namespace
{
PointCloud::Ptr mineral()
{
  auto cloud = std::make_shared<PointCloud>();
  for (int i = -10; i <= 10; ++i)
  {
    const float r = i > 5 ? .016f : .008f;
    for (int j = 0; j < 16; ++j)
    {
      const float theta = j * .39269908f;
      cloud->emplace_back(r * std::cos(theta), r * std::sin(theta), i * .005f);
    }
  }
  return cloud;
}

TEST(Registration, RecoverEitherAxisAfterRejectedPrevious)
{
  RegistrationConfig config;
  config.max_corr_dist = .015;
  config.max_registration_rmse = .007;
  auto source = mineral();
  for (float sign : {-1.f, 1.f})
  {
    auto target = std::make_shared<PointCloud>();
    for (const auto& p : *source)
      target->emplace_back(.5f + sign * p.z, p.y, -sign * p.x);
    const auto result = RegistrationModel(source).registerClouds(target, config, Eigen::Matrix4f::Identity());
    ASSERT_TRUE(result.accepted);
    EXPECT_NEAR(std::abs(result.transform(0, 2)), 1., .01);
    EXPECT_EQ(result.attempts, 2);
    EXPECT_NEAR(result.transform(0, 3), .5, .005);
  }
}

TEST(Registration, PreviousAndFallbackForAmbiguousAxis)
{
  auto source = std::make_shared<PointCloud>();
  auto target = std::make_shared<PointCloud>();
  for (float x : {-.01f, .01f})
    for (float y : {-.01f, .01f})
      for (float z : {-.01f, .01f})
      {
        source->emplace_back(x, y, z);
        target->emplace_back(.5f + x, y, z);
      }
  RegistrationConfig config;
  config.flip_initial_direction = true;
  Eigen::Matrix4f previous = Eigen::Matrix4f::Identity();
  previous(0, 3) = .5f;
  const auto warm = RegistrationModel(source).registerClouds(target, config, previous);
  ASSERT_TRUE(warm.accepted);
  EXPECT_NEAR(warm.transform(2, 2), 1., 1e-4);
  config.use_prev_init = false;
  const auto fallback = RegistrationModel(source).registerClouds(target, config, previous);
  ASSERT_TRUE(fallback.accepted);
  EXPECT_NEAR(fallback.transform(2, 2), -1., 1e-4);
}
TEST(Registration, PartialViewAndClutter)
{
  auto source = mineral();
  RegistrationModel model(source);
  RegistrationConfig cfg;
  cfg.max_corr_dist = .001;
  auto target = std::make_shared<PointCloud>();
  for (const auto& p : *source)
    if (p.y >= 0) target->push_back(p);
  const auto good = model.registerClouds(target, cfg, Eigen::Matrix4f::Identity());
  ASSERT_TRUE(good.accepted);
  EXPECT_NEAR(good.inlier_ratio, 1., 1e-6);
  EXPECT_NEAR(good.rmse, 0., 1e-5);
  for (int i = 0; i < 300; ++i) target->emplace_back(1.f, 0.f, .001f * i);
  EXPECT_FALSE(model.registerClouds(target, cfg, Eigen::Matrix4f::Identity()).accepted);
}

TEST(Registration, TinyPatchCannotPass)
{
  auto source = mineral();
  RegistrationConfig cfg;
  cfg.max_corr_dist = .001;
  cfg.centroid_init = false;
  auto patch = std::make_shared<PointCloud>();
  for (const auto& p : *source)
    if (std::abs(p.z) < .01f) patch->push_back(p);
  auto result = RegistrationModel(source).registerClouds(patch, cfg);
  EXPECT_FALSE(result.accepted);
  EXPECT_GT(result.inlier_ratio, .99);
  EXPECT_LT(result.axis_coverage, cfg.min_axis_coverage);
}

TEST(Registration, SinglePcaForSymmetricBody)
{
  auto source = mineral();
  source->erase(std::remove_if(source->begin(), source->end(),
      [](const auto& point) { return std::abs(point.z) > .0251f; }), source->end());
  RegistrationConfig config;
  for (bool flip : {false, true})
  {
    config.flip_initial_direction = flip;
    const auto result = RegistrationModel(source).registerClouds(source, config);
    ASSERT_TRUE(result.accepted);
    EXPECT_STREQ(result.initialization, "pca");
    EXPECT_EQ(result.attempts, 1);
    EXPECT_NEAR(result.transform(2, 2), 1., 1e-4);
  }
}
}  // namespace
