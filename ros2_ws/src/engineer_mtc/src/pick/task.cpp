#include "engineer_mtc/pick/task.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include "engineer_mtc/pick/continuity.hpp"
#include <moveit/robot_model/revolute_joint_model.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>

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
  const double relative_, absolute_;
  const Scaling approach_, extract_;
  trajectory_processing::TimeParameterizationPtr timing_;

public:
  CheckedPath(const Settings &settings, const std::shared_ptr<TailReport> &report)
      : report_(report), relative_(settings.jump_threshold), absolute_(settings.max_joint_step_deg),
        approach_(settings.approach), extract_(settings.extract)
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
      const auto start = from->getCurrentState().getGlobalLinkTransform(&link) * offset;
      std::ostringstream detail;
      detail << phase << " " << why << " requested_m=" << (target.translation()-start.translation()).norm();
      if (path && path->getWayPointCount())
      {
        const auto last = path->getLastWayPoint().getGlobalLinkTransform(&link) * offset;
        detail << " achieved_m=" << (last.translation()-start.translation()).norm()
               << " last_xyz=" << last.translation().transpose();
      }
      report_->failure = detail.str();
      path.reset();
      return Result{false, report_->failure};
    };
    const auto result =
        CartesianPath::plan(from, link, offset, target, group, timeout, path, constraints);
    if (!result || !path)
      return reject(result.message);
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
    const auto &scale = report_->approached ? extract_ : approach_;
    if (!timing_->computeTimeStamps(*path, scale.velocity, scale.acceleration))
      return reject("timing");
    report_->approached = true;
    return result;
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

// 明确连接到已经通过抓取和拔离验证的关节构型，不重新求一次 IK。
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const planning_scene::PlanningSceneConstPtr &initial,
                             const moveit::core::RobotState &goal)
{
  auto task = makeTask(node, settings.motion, "external pick: pregrasp", initial->getRobotModel());
  const MotionStages motion(node, settings.motion, MotionStages::Use::Pregrasp);
  motion.pipeline->setMaxVelocityScalingFactor(settings.pregrasp.velocity);
  motion.pipeline->setMaxAccelerationScalingFactor(settings.pregrasp.acceleration);
  motion.joints->setMaxVelocityScalingFactor(settings.gripper.velocity);
  motion.joints->setMaxAccelerationScalingFactor(settings.gripper.acceleration);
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
  motion.joints->setMaxVelocityScalingFactor(settings.gripper.velocity);
  motion.joints->setMaxAccelerationScalingFactor(settings.gripper.acceleration);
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
