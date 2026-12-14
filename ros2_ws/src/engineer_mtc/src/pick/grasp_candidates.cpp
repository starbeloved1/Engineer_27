#include "engineer_mtc/pick/grasp_candidates.hpp"
#include <moveit/robot_model/revolute_joint_model.h>
#include "engineer_mtc/pick/continuity.hpp"

namespace engineer_mtc::pick
{
std::vector<Direction> directions(const Settings &cfg, const Eigen::Isometry3d &object, bool multi)
{
  std::vector<Direction> out;
  // 物体 X 是布局法向。使预抓取点位于基座一侧，矿本身的姿态保持不变。
  const auto &r = object.linear();
  const double center = multi && r.col(0).dot(object.translation()) < 0 ? M_PI : 0.;
  auto add = [&](double degrees)
  {
    auto tcp = cfg.object_to_tcp;
    tcp.linear() =
        Eigen::AngleAxisd(center + degrees * M_PI / 180., Eigen::Vector3d::UnitZ()) * tcp.linear();
    auto target = computeGraspTargets(object, tcp, cfg.motion.robot.tip_to_tcp, cfg.approach_axis,
                                      cfg.pregrasp_distance);
    if (multi && std::abs(r.col(2).dot(target.grasp_tcp_base.linear() * cfg.approach_axis)) > 1e-6)
      throw std::invalid_argument("多矿接近方向须垂直于矿 Z 轴");
    out.push_back({degrees, target, {}});
  };
  add(0.);
  if (multi)
    for (double a = cfg.angle_step; a <= cfg.half_angle + 1e-9; a += cfg.angle_step)
    {
      add(a);
      add(-a);
    }
  return out;
}

bool addIk(Direction &d, const moveit::core::RobotState &initial, const Settings &cfg, bool randomize,
           double timeout, engineer_msg::msg::PickDiagnostics &stats)
{
  const auto &robot = cfg.motion.robot;
  auto state = initial;
  auto *group = state.getJointModelGroup(robot.group);
  if (!state.setToDefaultValues(robot.gripper_group, "open"))
    throw std::runtime_error("夹爪缺少 open 状态");
  if (randomize)
    state.setToRandomPositions(group);
  const Eigen::Isometry3d goal =
      initial.getGlobalLinkTransform(robot.base_frame) * d.targets.pregrasp_tip_base;
  if (!state.setFromIK(group, goal, robot.tip, timeout))
    return false;
  ++stats.ik_total;
  state.enforceBounds(group);
  state.update();
  if (!state.satisfiesBounds())
    return false;
  for (const auto &old : d.states)
    if (state.distance(old, group) < .1)
      return false;
  ++stats.ik_unique;
  d.states.push_back(state);
  return true;
}

// 只统计预抓取路径，和现场预抓取绕行的测量口径一致。
void travel(const moveit::core::RobotState &initial, const Settings &cfg,
            const moveit_task_constructor_msgs::msg::Solution &solution,
            engineer_msg::msg::PickCandidate &stats)
{
  const auto &robot = cfg.motion.robot;
  const auto &names = initial.getJointModelGroup(robot.group)->getVariableNames();
  auto state = initial;
  auto tcp = [&]() -> Eigen::Vector3d
  {
    return (state.getGlobalLinkTransform(robot.tip) * robot.tip_to_tcp).translation();
  };
  auto start = tcp(), last = start;
  stats.tcp_length = 0;
  stats.joint_travel_rad.assign(names.size(), 0.);
  for (const auto &segment : solution.sub_trajectory)
  {
    const auto &jt = segment.trajectory.joint_trajectory;
    for (const auto &pt : jt.points)
    {
      for (size_t i = 0; i < jt.joint_names.size(); ++i)
      {
        const auto &name = jt.joint_names[i];
        auto pos = std::find(names.begin(), names.end(), name);
        if (pos == names.end())
          continue;
        const auto *jm = state.getRobotModel()->getJointOfVariable(name);
        const bool continuous = jm->getType() == moveit::core::JointModel::REVOLUTE &&
                                static_cast<const moveit::core::RevoluteJointModel *>(jm)->isContinuous();
        stats.joint_travel_rad[pos - names.begin()] +=
            angularStep(state.getVariablePosition(name), pt.positions[i], continuous) * M_PI / 180.;
        state.setVariablePosition(name, pt.positions[i]);
      }
      auto here = tcp();
      stats.tcp_length += (here - last).norm();
      last = here;
    }
  }
  stats.tcp_distance = (last - start).norm();
  stats.detour_ratio = stats.tcp_distance > 1e-8 ? stats.tcp_length / stats.tcp_distance : 0.;
}
} // namespace engineer_mtc::pick
