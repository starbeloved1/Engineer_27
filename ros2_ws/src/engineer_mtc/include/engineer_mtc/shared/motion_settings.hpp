#pragma once
#include <Eigen/Geometry>
#include <string>

namespace engineer_mtc
{
/// 同一机器人共用的规划组、参考系和工具几何，由节点配置。
struct RobotSettings
{
  std::string group;
  std::string tip;
  std::string base_frame;
  std::string gripper_group;
  Eigen::Isometry3d tip_to_tcp;
};

/// 通用运动能力的输入；由业务 planner 填写，不读取参数或识别任务类型。
struct MotionSettings
{
  RobotSettings robot;
  std::string pipeline;
  std::string planner_id;
  double planning_time;
  double velocity_scale;
  double acceleration_scale;
  double cartesian_step;
  unsigned int planning_attempts;
};
} // namespace engineer_mtc
