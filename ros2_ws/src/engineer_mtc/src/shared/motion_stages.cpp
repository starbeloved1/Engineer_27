#include "engineer_mtc/shared/planning_resources.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/task_constructor/trajectory_execution_info.h>

namespace engineer_mtc
{
namespace
{
class ContactPose : public mtc::stages::GeneratePose
{
public:
  ContactPose() : mtc::stages::GeneratePose("contact pose") {}

  void compute() override
  {
    const auto *upstream = upstream_solutions_.pop();
    auto scene = upstream->end()->scene()->diff();
    const auto target = properties().get<geometry_msgs::msg::PoseStamped>("pose");
    if (!scene->knowsFrameTransform(target.header.frame_id))
    {
      mtc::SubTrajectory failure;
      failure.markAsFailure("未知目标坐标系: " + target.header.frame_id);
      spawn(mtc::InterfaceState(scene), std::move(failure));
      return;
    }
    mtc::InterfaceState state(scene);
    forwardProperties(*upstream->end(), state);
    state.properties().set("target_pose", target);
    spawn(std::move(state), 0.0);
  }
};
// 许可节点必须支持反向传播；普通 ModifyPlanningScene 会附加端点碰撞检查，
// 这里保持原执行器仅恢复 ACM 的行为，运动轨迹仍由各求解器检查。
class CollisionUpdateStage final : public mtc::PropagatingEitherWay
{
public:
  CollisionUpdateStage(const std::string &name, CollisionUpdate forward, CollisionUpdate backward)
      : PropagatingEitherWay(name), forward_(std::move(forward)), backward_(std::move(backward))
  {
  }
  void computeForward(const mtc::InterfaceState &from) override
  {
    auto scene = from.scene()->diff();
    mtc::SubTrajectory result;
    result.setComment(name());
    apply(*scene, forward_, result);
    sendForward(from, mtc::InterfaceState(scene), std::move(result));
  }
  void computeBackward(const mtc::InterfaceState &to) override
  {
    auto scene = to.scene()->diff();
    mtc::SubTrajectory result;
    result.setComment(name());
    apply(*scene, backward_, result);
    sendBackward(mtc::InterfaceState(scene), to, std::move(result));
  }

private:
  static void apply(planning_scene::PlanningScene &scene, const CollisionUpdate &update,
                    mtc::SubTrajectory &result)
  {
    try
    {
      auto &matrix = scene.getAllowedCollisionMatrixNonConst();
      update(matrix, scene);
      // Humble 的序列化可能漏掉没有显式行的默认项，先补齐实际 link／物体的行。
      auto names = scene.getRobotModel()->getLinkModelNames();
      const auto objects = scene.getWorld()->getObjectIds();
      names.insert(names.end(), objects.begin(), objects.end());
      for (const auto &name : names)
      {
        collision_detection::AllowedCollision::Type type;
        if (!matrix.hasEntry(name) && matrix.getDefaultEntry(name, type))
          matrix.setEntry(name, name, type == collision_detection::AllowedCollision::ALWAYS);
      }
      // MoveIt 的场景差分仅在 entry_names 非空时应用 ACM；显式 false 自配对
      // 让空／仅含默认项的恢复矩阵也能传输，不改变有效接触许可。
      moveit_msgs::msg::AllowedCollisionMatrix message;
      matrix.getMessage(message);
      if (message.entry_names.empty())
        matrix.setEntry(scene.getRobotModel()->getRootLinkName(),
                        scene.getRobotModel()->getRootLinkName(), false);
    }
    catch (const std::exception &error)
    {
      result.markAsFailure(error.what());
    }
  }
  CollisionUpdate forward_, backward_;
};
} // namespace

std::unique_ptr<mtc::Stage> collisionUpdate(const std::string &name, CollisionUpdate forward,
                                            CollisionUpdate backward)
{
  return std::make_unique<CollisionUpdateStage>(name, std::move(forward), std::move(backward));
}

ContactPairs::ContactPairs(const CollisionMatrix &baseline, std::string object,
                           std::vector<std::string> others)
    : object_(std::move(object))
{
  for (auto &other : others)
  {
    Entry entry{std::move(other), false, collision_detection::AllowedCollision::NEVER, {}};
    entry.present = baseline.getEntry(object_, entry.other, entry.type);
    if (entry.type == collision_detection::AllowedCollision::CONDITIONAL)
      baseline.getEntry(object_, entry.other, entry.predicate);
    entries_.push_back(std::move(entry));
  }
}

void ContactPairs::allow(CollisionMatrix &matrix) const
{
  for (const auto &entry : entries_)
    matrix.setEntry(object_, entry.other, true);
}

void ContactPairs::restore(CollisionMatrix &matrix) const
{
  for (const auto &entry : entries_)
  {
    if (!entry.present)
      matrix.removeEntry(object_, entry.other);
    else if (entry.type == collision_detection::AllowedCollision::CONDITIONAL)
    {
      auto predicate = entry.predicate;
      matrix.setEntry(object_, entry.other, predicate);
    }
    else
      matrix.setEntry(object_, entry.other,
                      entry.type == collision_detection::AllowedCollision::ALWAYS);
  }
}

MotionStages::MotionStages(const rclcpp::Node::SharedPtr &, const MotionSettings &config, Use use)
    : settings(config), joints(std::make_shared<mtc::solvers::JointInterpolationPlanner>())
{
  if (use != Use::Tail)
  {
    pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(
        settings.robot.resources->pipelines.at(settings.pipeline));
    pipeline->setPlannerId(settings.planner_id);
    pipeline->setProperty("num_planning_attempts", settings.planning_attempts);
  }
  if (use == Use::All)
  {
    cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setStepSize(settings.cartesian_step);
  }
  for (const auto &planner : std::vector<mtc::solvers::PlannerInterfacePtr>{pipeline, cartesian, joints})
    if (planner)
    {
      planner->setMaxVelocityScalingFactor(settings.robot.velocity_scale);
      planner->setMaxAccelerationScalingFactor(settings.robot.acceleration_scale);
    }
}

std::unique_ptr<mtc::Task> makeTask(const rclcpp::Node::SharedPtr &node,
                                    const MotionSettings &settings, const std::string &name,
                                    const moveit::core::RobotModelConstPtr &robot_model)
{
  // Humble normalizes even a leading slash in the Task namespace.
  // Use the bare node name for /engineer_mtc/{description,statistics,solution}.
  // 上述为原任务命名约定；当前预览改用完整轨迹，以下关闭独立 introspection。
  // Use the complete DisplayTrajectory for preview. Never create per-task
  // introspection executors: short-lived candidates can race cancel() with spin().
  auto task = std::make_unique<mtc::Task>(node->get_name(), false);
  task->setName(name);
  if (robot_model)
    task->setRobotModel(robot_model);
  else
    task->setRobotModel(settings.robot.resources->model);
  const auto &model = task->getRobotModel();
  if (!model->hasLinkModel(settings.robot.tip) ||
      !model->hasJointModelGroup(settings.robot.group) ||
      !model->hasJointModelGroup(settings.robot.gripper_group))
    throw std::invalid_argument("规划末端、机械臂组或夹爪组不在模型中");
  task->setProperty("group", settings.robot.group);
  task->setProperty("ik_frame", settings.robot.tip);
  task->setTimeout(settings.planning_time * 3);
  return task;
}

std::unique_ptr<mtc::stages::PredicateFilter> currentState()
{
  auto current = std::make_unique<mtc::stages::CurrentState>("current state");
  auto checked =
      std::make_unique<mtc::stages::PredicateFilter>("check current state", std::move(current));
  checked->setPredicate(
      [](const mtc::SolutionBase &solution, std::string &comment)
      {
        if (solution.end()->scene()->getCurrentState().satisfiesBounds())
          return true;
        comment = "当前状态超限";
        return false;
      });
  return checked;
}

std::unique_ptr<mtc::stages::MoveTo> gripperMove(const MotionStages &motion, bool close)
{
  auto stage = std::make_unique<mtc::stages::MoveTo>(close ? "close gripper" : "open gripper",
                                                     motion.joints);
  stage->setGroup(motion.settings.robot.gripper_group);
  stage->setGoal(close ? "closed" : "open");
  mtc::TrajectoryExecutionInfo info;
  info.controller_names = {"gripper_controller"};
  stage->setProperty("trajectory_execution_info", info);
  return stage;
}

std::unique_ptr<mtc::stages::Connect> armConnect(const MotionStages &motion,
                                                 const std::string &name)
{
  auto stage = std::make_unique<mtc::stages::Connect>(
      name,
      mtc::stages::Connect::GroupPlannerVector{{motion.settings.robot.group, motion.pipeline}});
  stage->setTimeout(motion.settings.planning_time);
  mtc::TrajectoryExecutionInfo info;
  info.controller_names = {"arm_controller"};
  stage->setProperty("trajectory_execution_info", info);
  return stage;
}

std::unique_ptr<mtc::stages::MoveRelative> relativeMove(const MotionStages &motion,
                                                        const std::string &name,
                                                        const Eigen::Vector3d &direction,
                                                        double distance, bool backward)
{
  const auto &settings = motion.settings;
  auto stage = std::make_unique<mtc::stages::MoveRelative>(name, motion.cartesian);
  stage->restrictDirection(backward ? mtc::PropagatingEitherWay::BACKWARD
                                    : mtc::PropagatingEitherWay::FORWARD);
  stage->setGroup(settings.robot.group);
  stage->setIKFrame(settings.robot.tip_to_tcp, settings.robot.tip);
  stage->setMinMaxDistance(distance, distance);
  geometry_msgs::msg::Vector3Stamped vector;
  vector.header.frame_id = settings.robot.base_frame;
  const Eigen::Vector3d axis = direction.normalized();
  vector.vector.x = axis.x();
  vector.vector.y = axis.y();
  vector.vector.z = axis.z();
  stage->setDirection(vector);
  mtc::TrajectoryExecutionInfo info;
  info.controller_names = {"arm_controller"};
  stage->setProperty("trajectory_execution_info", info);
  return stage;
}

std::unique_ptr<mtc::stages::ComputeIK> contactIK(const MotionStages &motion, mtc::Stage &monitor,
                                                  const std::string &name,
                                                  const Eigen::Isometry3d &goal,
                                                  unsigned int max_ik_solutions)
{
  auto pose = std::make_unique<ContactPose>();
  pose->setMonitoredStage(&monitor);
  geometry_msgs::msg::PoseStamped target;
  target.header.frame_id = motion.settings.robot.base_frame;
  target.pose = transformPose(goal);
  pose->setPose(target);
  auto ik = std::make_unique<mtc::stages::ComputeIK>(name, std::move(pose));
  ik->setGroup(motion.settings.robot.group);
  ik->setIKFrame(motion.settings.robot.tip);
  ik->setMaxIKSolutions(max_ik_solutions);
  ik->setMinSolutionDistance(.1);
  ik->setTimeout(std::min(1., motion.settings.planning_time * .2));
  ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
  return ik;
}

std::string storedObjectId(const std::string &active_id) { return active_id + "_stored"; }
} // namespace engineer_mtc
