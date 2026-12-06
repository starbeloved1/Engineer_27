#include "engineer_mtc/exchange/task.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>

namespace engineer_mtc::exchange
{
namespace
{
std::unique_ptr<mtc::SerialContainer>
createStage1(const MotionStages &motion, const Settings &settings, const GraspTargets &targets)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_1: exchange pregrasp");
  auto gripper = gripperMove(motion, false);
  auto *open = gripper.get();
  stage->insert(std::move(gripper));
  stage->insert(armConnect(motion, "reach exchange pregrasp"));
  stage->insert(contactIK(motion, *open, "exchange pregrasp IK", targets.pregrasp_tip_base,
                          settings.max_ik_solutions));
  return stage;
}

std::unique_ptr<mtc::SerialContainer>
createStage2(const MotionStages &motion, const Settings &settings, const GraspTargets &targets)
{
  auto stage = std::make_unique<mtc::SerialContainer>("stage_2: approach and grip pillar");
  stage->insert(relativeMove(motion, "approach exchange pillar",
                             targets.grasp_tcp_base.linear() * settings.approach_axis,
                             settings.pregrasp_distance));
  stage->insert(gripperMove(motion, true));
  // 首版只使用位姿目标，保留现有碰撞检查；固定兑换柱不附着到机械臂。
  return stage;
}
} // namespace

BuiltTask createPregraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                             const GraspTargets &targets)
{
  auto task = makeTask(node, settings.motion, "exchange: pregrasp");
  const MotionStages motion(node, settings.motion);
  task->add(currentState());
  auto stage = createStage1(motion, settings, targets);
  std::vector<StageBinding> stages{{stage.get(), false}};
  task->add(std::move(stage));
  return {std::move(task), std::move(stages)};
}

BuiltTask createGraspTask(const rclcpp::Node::SharedPtr &node, const Settings &settings,
                          const GraspTargets &targets,
                          const planning_scene::PlanningSceneConstPtr &start_scene)
{
  auto task =
      makeTask(node, settings.motion, "exchange: grip pillar", start_scene->getRobotModel());
  const MotionStages motion(node, settings.motion);
  task->add(std::make_unique<mtc::stages::FixedState>("exchange pregrasp end state",
                                                      start_scene->diff()));
  auto stage = createStage2(motion, settings, targets);
  std::vector<StageBinding> stages{{stage.get(), true}};
  task->add(std::move(stage));
  return {std::move(task), std::move(stages)};
}
} // namespace engineer_mtc::exchange
