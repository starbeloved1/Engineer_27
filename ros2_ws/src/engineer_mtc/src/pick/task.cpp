#include "engineer_mtc/pick/task.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>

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
CollisionUpdate allowPickContacts(const TaskSettings &settings)
{
  return
      [id = settings.object_id](CollisionMatrix &matrix, const planning_scene::PlanningScene &scene)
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

/// 阶段 1：开爪，到达预抓取位。
// OMPL规划预抓取路径
std::unique_ptr<mtc::SerialContainer> createStage1(const MotionStages &motion,
                                                   const GraspTargets &targets,
                                                   const CollisionMatrix &baseline)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_1: pregrasp");
  stage->insert(collisionUpdate("allow pick contacts", allowPickContacts(motion.settings),
                                restorePickContacts(baseline)));
  auto gripper = gripperMove(motion, false);
  auto *open = gripper.get();
  stage->insert(std::move(gripper));
  stage->insert(armConnect(motion, "reach pregrasp"));
  stage->insert(contactIK(motion, *open, "pregrasp IK", targets.pregrasp_tip_base, /*pick=*/true));
  stage->insert(collisionUpdate("restore pick contacts", restorePickContacts(baseline),
                                allowPickContacts(motion.settings)));
  return stage;
}

/// 阶段 2：接近、闭爪并附着矿。
std::unique_ptr<mtc::SerialContainer> createStage2(const MotionStages &motion,
                                                   const GraspTargets &targets,
                                                   const CollisionMatrix &baseline)
{
  const auto &settings = motion.settings;
  auto stage = std::make_unique<mtc::SerialContainer>("stage_2: grasp and attach");
  stage->insert(collisionUpdate("allow pick contacts", allowPickContacts(motion.settings),
                                restorePickContacts(baseline)));
  stage->insert(relativeMove(motion, "approach waist",
                             targets.grasp_tcp_base.linear() * settings.approach_axis,
                             settings.distance));
  stage->insert(gripperMove(motion, true));

  auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach energy");
  attach->restrictDirection(mtc::PropagatingEitherWay::FORWARD);
  attach->setCallback(
      [id = settings.object_id, tip = settings.tip, links = settings.touch_links](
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
                                allowPickContacts(motion.settings)));
  return stage;
}

/// 阶段 3：沿矿轴拔离。
std::unique_ptr<mtc::SerialContainer> createStage3(const MotionStages &motion,
                                                   const GraspTargets &targets,
                                                   const CollisionMatrix &baseline)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_3: extract");
  stage->insert(collisionUpdate("allow pick contacts", allowPickContacts(motion.settings),
                                restorePickContacts(baseline)));
  stage->insert(relativeMove(motion, "extract along object axis",
                             targets.object_base.linear() * motion.settings.extraction_axis,
                             motion.settings.extraction_distance));
  stage->insert(collisionUpdate("restore pick contacts", restorePickContacts(baseline),
                                allowPickContacts(motion.settings)));
  return stage;
}
} // namespace

// 组装预抓取 Task
BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const TaskSettings &settings,
                             const GraspTargets &targets, const CollisionMatrix &baseline)
{
  auto task = makeTask(node, settings, "external pick: pregrasp");
  std::vector<StageBinding> stages;
  const MotionStages motion(node, settings);
  task->add(currentState());
  {
    auto stage = createStage1(motion, targets, baseline);
    stages.push_back({stage.get(), false});
    task->add(std::move(stage));
  }
  return {std::move(task), std::move(stages)};
}

// 组装阶段2和3的Task
BuiltTask createPickTailTask(const rclcpp::Node::SharedPtr &node, const TaskSettings &settings,
                             const GraspTargets &targets,
                             const planning_scene::PlanningSceneConstPtr &start_scene)
{
  auto task =
      makeTask(node, settings, "external pick: grasp and extract", start_scene->getRobotModel());
  const CollisionMatrix baseline(start_scene->getAllowedCollisionMatrix());
  std::vector<StageBinding> stages;
  const MotionStages motion(node, settings);
  task->add(std::make_unique<mtc::stages::FixedState>("pregrasp end state", start_scene->diff()));
  {
    auto stage = createStage2(motion, targets, baseline);
    stages.push_back({stage.get(), true});
    task->add(std::move(stage));
  }
  {
    auto stage = createStage3(motion, targets, baseline);
    stages.push_back({stage.get(), false});
    task->add(std::move(stage));
  }
  return {std::move(task), std::move(stages)};
}
} // namespace engineer_mtc::pick
