#pragma once
#include <Eigen/Geometry>
#include <string>
#include <memory>

namespace engineer_mtc
{
/// 同一机器人共用的规划组、参考系、工具几何与运动缩放，由节点配置。
struct PlanningResources;
struct RobotSettings
{
  std::shared_ptr<PlanningResources> resources;
  std::string group;
  std::string tip;
  std::string base_frame;
  std::string gripper_group;
  Eigen::Isometry3d tip_to_tcp;
  double velocity_scale{1.0};
  double acceleration_scale{1.0};
};

/// 通用运动能力的输入；由业务 planner 填写，不读取参数或识别任务类型。
struct MotionSettings
{
  RobotSettings robot;
  std::string pipeline;
  std::string planner_id;
  double planning_time;
  double cartesian_step;
  unsigned int planning_attempts;
};
} // namespace engineer_mtc
