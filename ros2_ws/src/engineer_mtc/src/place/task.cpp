#include "engineer_mtc/place/task.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/trajectory_execution_info.h>

namespace engineer_mtc::place
{
namespace
{
ContactPairs carriedPlaceContacts(const CollisionMatrix &baseline, const Settings &settings,
                                  std::vector<std::string> links)
{
  links.insert(links.end(), settings.storage_contact_objects.begin(),
               settings.storage_contact_objects.end());
  return ContactPairs(baseline, settings.object_id, std::move(links));
}

/// 阶段 1：持矿搬运到预存矿位。
std::unique_ptr<mtc::SerialContainer>
createStage1(const MotionStages &motion, const ContactPairs &arm_base, const ContactPairs &carried,
             const ContactPairs &tool_slot, mtc::Stage *&monitor)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_1: transfer");
  const auto allow =
      [arm_base, carried, tool_slot](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  {
    arm_base.allow(matrix);
    carried.allow(matrix);
    tool_slot.allow(matrix);
  };
  const auto restore =
      [arm_base, carried, tool_slot](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  {
    arm_base.restore(matrix);
    carried.restore(matrix);
    tool_slot.restore(matrix);
  };
  auto permission = collisionUpdate("allow transfer contacts", allow, restore);
  // IK 监控这一已知的前置状态，不等待尚未求解的 Connect 末态。
  monitor = permission.get();
  stage->insert(std::move(permission));
  stage->insert(armConnect(motion, "reach prestorage"));
  stage->insert(collisionUpdate("restore transfer contacts", restore, allow));
  return stage;
}

/// 阶段 2：入槽、松爪、解附着并退爪。
std::unique_ptr<mtc::SerialContainer>
createStage2(const MotionStages &motion, const Settings &settings, mtc::Stage &start,
             const Eigen::Isometry3d &storage_tip, const ContactPairs &arm_base,
             const ContactPairs &carried, const ContactPairs &tool_slot,
             const ContactPairs &gripper)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_2: store and retreat");
  const auto allow =
      [arm_base, carried, tool_slot](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  {
    arm_base.allow(matrix);
    carried.allow(matrix);
    tool_slot.allow(matrix);
  };
  const auto restore =
      [arm_base, carried, tool_slot](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  {
    arm_base.restore(matrix);
    carried.restore(matrix);
    tool_slot.restore(matrix);
  };
  stage->insert(collisionUpdate("allow storage contacts", allow, restore));
  stage->insert(relativeMove(motion, "lower to storage", settings.storage_axis,
                             settings.storage_distance, true));
  stage->insert(contactIK(motion, start, "storage IK", storage_tip, settings.max_ik_solutions));
  stage->insert(gripperMove(motion, false));

  auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>("detach energy");
  detach->restrictDirection(mtc::PropagatingEitherWay::FORWARD);
  detach->detachObject(settings.object_id, settings.motion.robot.tip);
  detach->setCallback(
      [gripper, carried, id = settings.object_id](const planning_scene::PlanningScenePtr &scene,
                                                  const mtc::PropertyMap &)
      {
        auto &matrix = scene->getAllowedCollisionMatrixNonConst();
        carried.restore(matrix);
        // 放下的矿仍与车体接触，退爪时只保留必要的接触对。
        matrix.setEntry(id, scene->getRobotModel()->getRootLinkName(), true);
        gripper.allow(matrix);
      });
  stage->insert(std::move(detach));
  stage->insert(relativeMove(motion, "retreat empty gripper",
                             -storage_tip.linear() * settings.motion.robot.tip_to_tcp.linear() *
                                 settings.approach_axis,
                             settings.retreat_distance));

  auto store = std::make_unique<mtc::stages::ModifyPlanningScene>(
      "restore storage contacts and keep stored energy");
  store->restrictDirection(mtc::PropagatingEitherWay::FORWARD);
  store->setCallback(
      [arm_base, carried, tool_slot, id = settings.object_id](
          const planning_scene::PlanningScenePtr &scene, const mtc::PropertyMap &)
      {
        auto &matrix = scene->getAllowedCollisionMatrixNonConst();
        arm_base.restore(matrix);
        carried.restore(matrix);
        tool_slot.restore(matrix);
        moveit_msgs::msg::CollisionObject stored;
        if (!scene->getCollisionObjectMsg(stored, id))
          throw std::runtime_error("退爪后场景缺少已经放置的矿");
        // Keep the placed geometry for return and future plans. Vision reuses the active ID.
        stored.id = storedObjectId(id);
        if (scene->getWorld()->hasObject(stored.id))
          throw std::runtime_error("存矿位已占用");
        moveit_msgs::msg::CollisionObject remove;
        remove.id = id;
        remove.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        if (!scene->processCollisionObjectMsg(remove) || !scene->processCollisionObjectMsg(stored))
          throw std::runtime_error("无法保留槽内矿碰撞体");
        matrix.setEntry(stored.id, scene->getRobotModel()->getRootLinkName(), true);
      });
  stage->insert(std::move(store));
  return stage;
}

/// 阶段 3：回 home 并闭合空夹爪。
std::unique_ptr<mtc::SerialContainer> createStage3(const MotionStages &motion,
                                                   const ContactPairs &arm_base)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_3: home");
  const auto allow = [arm_base](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  { arm_base.allow(matrix); };
  const auto restore = [arm_base](CollisionMatrix &matrix, const planning_scene::PlanningScene &)
  { arm_base.restore(matrix); };
  stage->insert(collisionUpdate("allow return contacts", allow, restore));
  auto home = std::make_unique<mtc::stages::MoveTo>("return home", motion.pipeline);
  home->setGroup(motion.settings.robot.group);
  home->setGoal("home");
  home->setTimeout(motion.settings.planning_time);
  mtc::TrajectoryExecutionInfo info;
  info.controller_names = {"arm_controller"};
  home->setProperty("trajectory_execution_info", info);
  stage->insert(std::move(home));
  stage->insert(gripperMove(motion, true));
  stage->insert(collisionUpdate("restore return contacts", restore, allow));
  return stage;
}
} // namespace

BuiltTask createPlaceTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                          const Eigen::Isometry3d &storage_tip, const CollisionMatrix &baseline)
{
  auto task = makeTask(node, settings.motion, "place held energy");
  for (const auto &link : settings.touch_links)
    if (!task->getRobotModel()->hasLinkModel(link))
      throw std::invalid_argument("未知接触 link: " + link);
  std::vector<StageBinding> stages;
  const MotionStages motion(node, settings.motion);
  const auto &model = *task->getRobotModel();
  const ContactPairs arm_base(
      baseline, model.getRootLinkName(),
      model.getJointModelGroup(settings.motion.robot.group)->getLinkModelNames());
  // 26 的 claw_execute_link 包含随爪运动的矿形几何，27 用实际附着的矿表示。
  const auto carried = carriedPlaceContacts(baseline, settings, model.getLinkModelNames());
  const ContactPairs tool_slot(baseline, settings.motion.robot.tip,
                               settings.storage_contact_objects);
  const ContactPairs gripper(baseline, settings.object_id, settings.touch_links);
  task->add(currentState());
  mtc::Stage *start = nullptr;
  {
    auto stage = createStage1(motion, arm_base, carried, tool_slot, start);
    stages.push_back({stage.get(), false});
    task->add(std::move(stage));
  }
  {
    auto stage =
        createStage2(motion, settings, *start, storage_tip, arm_base, carried, tool_slot, gripper);
    stages.push_back({stage.get(), true});
    task->add(std::move(stage));
  }
  {
    auto stage = createStage3(motion, arm_base);
    stages.push_back({stage.get(), false});
    task->add(std::move(stage));
  }
  return {std::move(task), std::move(stages)};
}
} // namespace engineer_mtc::place
