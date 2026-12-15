#include "engineer_mtc/pick/task.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include "engineer_mtc/pick/continuity.hpp"
#include <moveit/robot_model/revolute_joint_model.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/kinematic_constraints/kinematic_constraint.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <sstream>
#include <Eigen/SVD>
#include <chrono>
#include <typeinfo>

namespace engineer_mtc::pick
{
namespace
{
void relaxPickCollisions(CollisionMatrix &matrix, const std::vector<std::string> &links,
                         const std::vector<std::string> &objects)
{
  for (size_t i = 0; i < links.size(); ++i)
  {
    matrix.setDefaultEntry(links[i], true);
    for (size_t j = i + 1; j < links.size(); ++j)
      matrix.setEntry(links[i], links[j], true);
    for (const auto &object : objects)
      matrix.setEntry(links[i], object, true);
  }
}

// 正常碰撞变化只由阶段内的这两个节点发出，均随选中解执行。
CollisionUpdate allowPickContacts(const Settings &settings)
{
  return [id = settings.object_id](CollisionMatrix &matrix, const planning_scene::PlanningScene &scene)
  {
    auto objects = scene.getWorld()->getObjectIds();
    objects.push_back(id); // 附着后不再位于世界物体列表中。
    relaxPickCollisions(matrix, scene.getRobotModel()->getLinkModelNames(), objects);
  };
}
CollisionUpdate restorePickContacts(const CollisionMatrix &baseline)
{
  return [baseline](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  {
    matrix = baseline;
  };
}

// MTC 的默认时间参数化可能重采样。先拿完整原始点，再同时判定两种跳变。
class CheckedPath final : public mtc::solvers::CartesianPath
{
  std::shared_ptr<TailReport> report_;
  const double relative_, absolute_, velocity_, acceleration_;
  trajectory_processing::TimeParameterizationPtr timing_;

public:
  CheckedPath(const Settings &settings, const std::shared_ptr<TailReport> &report)
      : report_(report), relative_(settings.jump_threshold), absolute_(settings.max_joint_step_deg),
        velocity_(settings.motion.robot.velocity_scale),
        acceleration_(settings.motion.robot.acceleration_scale)
  {
    timing_ = properties().get<trajectory_processing::TimeParameterizationPtr>("time_parameterization");
    if (!timing_)
      timing_ = std::make_shared<trajectory_processing::TimeOptimalTrajectoryGeneration>();
    setTimeParameterization({});
    setJumpThreshold(0.); // 在下方对未截断的完整序列检查，保留失败点信息
    setStepSize(settings.motion.cartesian_step);
    setMinFraction(1.);
  }
  using CartesianPath::plan;
  Result plan(const planning_scene::PlanningSceneConstPtr &from, const moveit::core::LinkModel &link,
              const Eigen::Isometry3d &offset, const Eigen::Isometry3d &target,
              const moveit::core::JointModelGroup *group, double timeout,
              robot_trajectory::RobotTrajectoryPtr &path,
              const moveit_msgs::msg::Constraints &constraints) override
  {
    const std::string phase = report_->approached ? "extract" : "approach";
    auto reject = [&](const std::string &why)
    {
      report_->failure = phase + " " + why;
      path.reset();
      return Result{false, report_->failure};
    };
    // 与 CartesianPath 使用同一插值器及有效性条件，只在原回调中收集拒绝信息。
    // 底层笛卡尔插值接口不使用 timeout；不为诊断额外重跑 IK。
    (void)timeout;
    auto scene = from->diff();
    kinematic_constraints::KinematicConstraintSet checks(scene->getRobotModel());
    checks.add(constraints, scene->getTransforms());
    size_t rejected = 0;
    std::string invalid;
    auto validity = [&](moveit::core::RobotState *candidate,
                        const moveit::core::JointModelGroup *jmg, const double *positions)
    {
      candidate->setJointGroupPositions(jmg, positions);
      candidate->update();
      const bool collision = scene->isStateColliding(
          static_cast<const moveit::core::RobotState &>(*candidate), jmg->getName());
      const bool constraint_ok = !collision && checks.decide(*candidate).satisfied;
      if (!collision && constraint_ok)
      {
        // 只保留最后一个有效点之后的拒绝，避免把已被替代的 IK 候选当作终止原因。
        rejected = 0;
        invalid.clear();
        return true;
      }
      ++rejected;
      if (invalid.empty())
      {
        std::ostringstream detail;
        detail.precision(9);
        detail << "validity=" << (collision ? "collision" : "path_constraints")
               << " bounds_ok=" << candidate->satisfiesBounds(jmg);
        if (collision)
        {
          collision_detection::CollisionRequest request;
          collision_detection::CollisionResult contacts;
          request.group_name = jmg->getName();
          request.contacts = true;
          request.max_contacts = 3;
          scene->checkCollision(request, contacts, *candidate);
          for (const auto &pair : contacts.contacts)
            detail << " contact=" << pair.first.first << "/" << pair.first.second;
        }
        for (const auto &name : jmg->getVariableNames())
          detail << " rejected_" << name << "=" << candidate->getVariablePosition(name);
        invalid = detail.str();
      }
      return false;
    };
    const auto &props = properties();
    std::vector<moveit::core::RobotStatePtr> waypoints;
    const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
        &scene->getCurrentStateNonConst(), group, waypoints, &link, target, true,
        moveit::core::MaxEEFStep(props.get<double>("step_size")),
        moveit::core::JumpThreshold(props.get<double>("jump_threshold")), validity,
        props.get<kinematics::KinematicsQueryOptions>("kinematics_options"),
        props.get<kinematics::KinematicsBase::IKCostFn>("kinematics_cost_fn"), offset);
    path = std::make_shared<robot_trajectory::RobotTrajectory>(scene->getRobotModel(), group);
    for (const auto &waypoint : waypoints)
      path->addSuffixWayPoint(waypoint, 0.);
    if (fraction < props.get<double>("min_fraction") || waypoints.empty())
    {
      std::ostringstream detail;
      detail.precision(9);
      const auto start = from->getCurrentState().getGlobalLinkTransform(&link) * offset;
      const auto last = waypoints.empty() ? start : waypoints.back()->getGlobalLinkTransform(&link) * offset;
      const moveit::core::MaxEEFStep step(props.get<double>("step_size"));
      const Eigen::Quaterniond start_rotation(start.linear()), target_rotation(target.linear());
      const auto translation_steps = static_cast<size_t>(
          std::floor((target.translation() - start.translation()).norm() / step.translation));
      const auto rotation_steps = static_cast<size_t>(
          std::floor(start_rotation.angularDistance(target_rotation) / step.rotation));
      const size_t total_steps = std::max(translation_steps, rotation_steps) + 1;
      const double next_fraction = std::min(1., static_cast<double>(waypoints.size()) / total_steps);
      Eigen::Isometry3d next = Eigen::Isometry3d::Identity();
      next.linear() = start_rotation.slerp(next_fraction, target_rotation).toRotationMatrix();
      next.translation() = start.translation() + next_fraction * (target.translation() - start.translation());
      detail << "CartesianPath: min_fraction not met. Achieved: " << fraction
             << " valid_points=" << waypoints.size()
             << " next_step=" << waypoints.size()
             << "/" << total_steps
             << " frame=" << scene->getPlanningFrame()
             << " start_xyz=" << start.translation().transpose()
             << " target_xyz=" << target.translation().transpose()
             << " last_xyz=" << last.translation().transpose()
             << " next_xyz=" << next.translation().transpose()
             << " next_quat_xyzw=" << Eigen::Quaterniond(next.linear()).coeffs().transpose();
      const auto rotation = Eigen::Quaterniond(target.linear());
      detail << " target_quat_xyzw=" << rotation.coeffs().transpose()
             << " traveled_m=" << (last.translation() - start.translation()).norm()
             << " requested_m=" << (target.translation() - start.translation()).norm()
             << " rejected_after_last=" << rejected;
      detail << " " << (invalid.empty() ? "IK_no_solution_before_validity_callback (internal reason unknown)" : invalid);
      const auto &last_state = waypoints.empty() ? from->getCurrentState() : *waypoints.back();
      report_->failure_scene = scene;
      report_->failure_state = std::make_shared<moveit::core::RobotState>(last_state);
      report_->failure_tip_target = next * offset.inverse();
      report_->failure_offset = offset.translation();
      report_->failure_link = link.getName();
      report_->failure_phase = phase;
      for (const auto &name : group->getVariableNames())
      {
        const auto &bounds = scene->getRobotModel()->getVariableBounds(name);
        detail << " last_" << name << "=" << last_state.getVariablePosition(name);
        if (bounds.position_bounded_)
          detail << " bounds=[" << bounds.min_position_ << "," << bounds.max_position_ << "]";
      }
      return reject(detail.str());
    }
    std::vector<JointStep> steps;
    for (size_t i = 1; i < path->getWayPointCount(); ++i)
    {
      const auto &a = path->getWayPoint(i - 1);
      const auto &b = path->getWayPoint(i);
      JointStep step;
      step.distance = a.distance(b, group);
      for (auto *j : group->getActiveJointModels())
      {
        if (j->getType() != moveit::core::JointModel::REVOLUTE)
          continue;
        const auto x = *a.getJointPositions(j), y = *b.getJointPositions(j);
        const auto delta =
            angularStep(x, y, static_cast<const moveit::core::RevoluteJointModel *>(j)->isContinuous());
        if (!std::isfinite(delta))
          return reject("invalid joint");
        if (delta > step.degrees)
          step = {step.distance, delta, j->getName(), x, y};
      }
      report_->max_step_deg = std::max(report_->max_step_deg, step.degrees);
      steps.push_back(step);
    }
    const auto error = discontinuity(steps, relative_, absolute_);
    if (!error.empty())
      return reject(error);
    if (!timing_->computeTimeStamps(*path, velocity_, acceleration_))
      return reject("timing");
    report_->approached = true;
    return Result{true, "achieved fraction: " + std::to_string(fraction)};
  }
};

/// 阶段 2：接近、闭爪并附着矿。
std::unique_ptr<mtc::SerialContainer> createStage2(const MotionStages &motion, const Settings &settings,
                                                   const GraspTargets &targets,
                                                   const CollisionMatrix &baseline)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_2: grasp and attach");
  stage->insert(
      collisionUpdate("allow pick contacts", allowPickContacts(settings), restorePickContacts(baseline)));
  stage->insert(relativeMove(motion, "approach waist",
                             targets.grasp_tcp_base.linear() * settings.approach_axis,
                             settings.pregrasp_distance));
  stage->insert(gripperMove(motion, true));

  auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach energy");
  attach->restrictDirection(mtc::PropagatingEitherWay::FORWARD);
  attach->setCallback(
      [id = settings.object_id, tip = settings.motion.robot.tip, links = settings.touch_links](
          const planning_scene::PlanningScenePtr &scene, const mtc::PropertyMap &)
      {
        moveit_msgs::msg::AttachedCollisionObject object;
        object.link_name = tip;
        object.touch_links = links;
        object.object.id = id;
        object.object.operation = moveit_msgs::msg::CollisionObject::ADD;
        if (!scene->processAttachedCollisionObjectMsg(object))
          throw std::runtime_error("无法将矿附着到末端");
      });
  stage->insert(std::move(attach));
  stage->insert(collisionUpdate("restore pick contacts", restorePickContacts(baseline),
                                allowPickContacts(settings)));
  return stage;
}

/// 阶段 3：沿矿轴拔离。
std::unique_ptr<mtc::SerialContainer> createStage3(const MotionStages &motion, const Settings &settings,
                                                   const GraspTargets &targets,
                                                   const CollisionMatrix &baseline)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_3: extract");
  stage->insert(
      collisionUpdate("allow pick contacts", allowPickContacts(settings), restorePickContacts(baseline)));
  stage->insert(relativeMove(motion, "extract along object axis",
                             targets.object_base.linear() * settings.extraction_axis,
                             settings.extraction_distance));
  stage->insert(collisionUpdate("restore pick contacts", restorePickContacts(baseline),
                                allowPickContacts(settings)));
  return stage;
}
} // namespace

std::string diagnoseIkFailure(const TailReport &report, const Settings &settings,
                              const std::function<bool()> &canceled)
{
  if (!report.failure_state || !report.failure_scene)
    return "no failure snapshot";
  const auto &last = *report.failure_state;
  const auto *group = last.getJointModelGroup(settings.motion.robot.group);
  const auto *link = last.getRobotModel()->getLinkModel(report.failure_link);
  std::ostringstream out;
  out.precision(7);
  out << "diagnostic_only phase=" << report.failure_phase
      << " tip=" << report.failure_link << " timeout_per_seed_s=0.02"
      << " group_default_timeout_s=" << group->getDefaultIKTimeout();
  if (const auto solver = group->getSolverInstance())
    out << " solver_type=" << typeid(*solver).name() << " solver_base=" << solver->getBaseFrame()
        << " solver_default_timeout_s=" << solver->getDefaultTimeout();
  Eigen::MatrixXd jacobian;
  if (last.getJacobian(group, link, report.failure_offset, jacobian) && jacobian.allFinite())
  {
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian);
    const auto &s = svd.singularValues();
    if (s.size())
    {
      out << " jacobian_sigma=" << s.transpose();
      out << " sigma_min/max=" << (s[0] > 0. ? s[s.size() - 1] / s[0] : 0.);
    }
  }
  // 明确指定三种初值；主搜索已结束，诊断不重试整个路径。
  for (unsigned attempt = 0; attempt < 3; ++attempt)
  {
    if (canceled() || !rclcpp::ok())
    {
      out << " diagnostic_canceled";
      break;
    }
    auto probe = last;
    const auto &names = group->getVariableNames();
    for (size_t i = 0; i < names.size(); ++i)
    {
      if (attempt == 1)
        probe.setVariablePosition(names[i], 0.);
      else if (attempt == 2)
        probe.setVariablePosition(names[i], last.getVariablePosition(names[i]) + (i % 2 ? -.1 : .1));
    }
    probe.enforceBounds(group);
    probe.update();
    const auto start = std::chrono::steady_clock::now();
    const bool solved = probe.setFromIK(group, report.failure_tip_target, report.failure_link, .02);
    out << " seed=" << (attempt == 0 ? "last" : attempt == 1 ? "zero" : "nearby")
        << " solved=" << solved << " ms="
        << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (!solved)
      continue; // 不把不同初值复核无解当作几何不可达证明。
    probe.update();
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult collision;
    request.group_name = group->getName();
    request.contacts = true;
    request.max_contacts = 3;
    report.failure_scene->checkCollision(request, collision, probe);
    const auto actual = probe.getGlobalLinkTransform(link);
    out << " bounds_ok=" << probe.satisfiesBounds(group) << " collision=" << collision.collision
        << " fk_position_error_m=" << (actual.translation() - report.failure_tip_target.translation()).norm()
        << " fk_rotation_error_rad=" << Eigen::Quaterniond(actual.linear()).angularDistance(
                                                Eigen::Quaterniond(report.failure_tip_target.linear()));
    for (const auto &pair : collision.contacts)
      out << " contact=" << pair.first.first << "/" << pair.first.second;
    double max_step = 0.;
    bool serial_range = true;
    for (const auto *joint : group->getActiveJointModels())
    {
      if (joint->getType() != moveit::core::JointModel::REVOLUTE)
        continue;
      const double before = *last.getJointPositions(joint), after = *probe.getJointPositions(joint);
      max_step = std::max(max_step, angularStep(before, after,
          static_cast<const moveit::core::RevoluteJointModel *>(joint)->isContinuous()));
      serial_range = serial_range && std::abs(after) <= M_PI + 1e-10;
      out << " " << joint->getName() << "=" << after;
    }
    out << " max_raw_step_deg=" << max_step << " raw_pm180_ok=" << serial_range;
  }
  return out.str();
}

// 明确连接到已经通过抓取和拔离验证的关节构型，不重新求一次 IK。
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const planning_scene::PlanningSceneConstPtr &initial,
                             const moveit::core::RobotState &goal)
{
  auto task = makeTask(node, settings.motion, "external pick: pregrasp", initial->getRobotModel());
  const MotionStages motion(node, settings.motion, MotionStages::Use::Pregrasp);
  const auto baseline = initial->getAllowedCollisionMatrix();
  task->add(std::make_unique<mtc::stages::FixedState>("current snapshot", initial->diff()));
  auto stage = std::make_unique<mtc::SerialContainer>("stage_1: pregrasp");
  stage->insert(
      collisionUpdate("allow pick contacts", allowPickContacts(settings), restorePickContacts(baseline)));
  stage->insert(gripperMove(motion, false));
  auto move = std::make_unique<mtc::stages::MoveTo>("reach pregrasp", motion.pipeline);
  move->setGroup(settings.motion.robot.group);
  move->setTimeout(settings.motion.planning_time);
  std::map<std::string, double> joints;
  for (const auto &name : goal.getJointModelGroup(settings.motion.robot.group)->getVariableNames())
    joints[name] = goal.getVariablePosition(name);
  move->setGoal(joints);
  mtc::TrajectoryExecutionInfo info;
  info.controller_names = {"arm_controller"};
  move->setProperty("trajectory_execution_info", info);
  stage->insert(std::move(move));
  stage->insert(collisionUpdate("restore pick contacts", restorePickContacts(baseline),
                                allowPickContacts(settings)));
  std::vector<StageBinding> stages{{stage.get(), false}};
  task->add(std::move(stage));
  return {std::move(task), std::move(stages)};
}

// 组装阶段2和3的Task
BuiltTask createPickTailTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets,
                             const planning_scene::PlanningSceneConstPtr &start_scene,
                             const std::shared_ptr<TailReport> &report)
{
  auto task =
      makeTask(node, settings.motion, "external pick: grasp and extract", start_scene->getRobotModel());
  const CollisionMatrix baseline(start_scene->getAllowedCollisionMatrix());
  for (const auto &link : settings.touch_links)
    if (!task->getRobotModel()->hasLinkModel(link))
      throw std::invalid_argument("未知接触 link: " + link);
  std::vector<StageBinding> stages;
  MotionStages motion(node, settings.motion, MotionStages::Use::Tail);
  motion.cartesian = std::make_shared<CheckedPath>(settings, report);
  auto start = start_scene->diff();
  // FixedState 与紧随其后的接近动作使用同一 ACM，恢复节点仍使用原始基准。
  allowPickContacts(settings)(start->getAllowedCollisionMatrixNonConst(), *start);
  task->add(std::make_unique<mtc::stages::FixedState>("pregrasp end state", start));
  {
    auto stage = createStage2(motion, settings, targets, baseline);
    stages.push_back({stage.get(), true});
    task->add(std::move(stage));
  }
  {
    auto stage = createStage3(motion, settings, targets, baseline);
    stages.push_back({stage.get(), false});
    task->add(std::move(stage));
  }
  return {std::move(task), std::move(stages)};
}
} // namespace engineer_mtc::pick
