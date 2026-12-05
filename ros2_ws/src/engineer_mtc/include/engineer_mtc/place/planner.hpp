#pragma once
#include "engineer_mtc/shared/execution_plan.hpp"
#include "engineer_mtc/place/task.hpp"
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Geometry>

namespace engineer_mtc
{
struct MtcRuntime;
class MtcFeedback;
class TargetProcessor;
class TaskPlanner;
} // namespace engineer_mtc

namespace engineer_mtc::place
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot, const std::string &object_id);

struct PlaceTarget
{
  Eigen::Isometry3d storage_tip;
  Eigen::Isometry3d storage_tcp;
  Eigen::Isometry3d prestorage_tcp;
  moveit_msgs::msg::AllowedCollisionMatrix baseline;
};
class PlacePlanner
{
public:
  PlacePlanner(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
               TargetProcessor &target, TaskPlanner &common)
      : node_(node), runtime_(runtime), feedback_(feedback), target_(target), common_(common)
  {
  }
  /// 当前持矿状态是独立入口条件，不读取取矿历史。
  PlaceTarget inspectTarget(const Settings &settings);
  ExecutionPlan plan();

private:
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TargetProcessor &target_;
  TaskPlanner &common_;
};
} // namespace engineer_mtc::place
