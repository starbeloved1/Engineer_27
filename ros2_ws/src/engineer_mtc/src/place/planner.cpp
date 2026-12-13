#include "engineer_mtc/place/planner.hpp"
#include "engineer_mtc/node/parameters.hpp"
#include "engineer_mtc/place/task.hpp"
#include "engineer_mtc/place/execution.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/shared/mtc_solver.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/storage.h>
#include <sstream>

namespace engineer_mtc::place
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot, const std::string &object_id)
{
  using namespace parameters;
  Settings settings;
  settings.motion = motion(node, "place", robot);
  settings.storage_pose = xyzRpyTransform(
      read(node, "place.storage_xyz",
           std::vector<double>{-.277770576390778, .230947485257963, .19}),
      read(node, "place.storage_rpy", std::vector<double>{3.141592653589793, 0., 2.09439510}));
  settings.approach_axis = axis(node, "place.approach_axis", {1, 0, 0});
  settings.storage_axis = axis(node, "place.storage_insertion_axis", {0, 0, -1});
  settings.storage_distance = positive(node, "place.storage_distance", .10);
  settings.retreat_distance = positive(node, "place.retreat_distance", .07);
  settings.max_ik_solutions = count(node, "place.max_ik_solutions", 10);
  settings.max_task_solutions = count(node, "place.max_task_solutions", 8);
  settings.object_id = object_id;
  settings.touch_links = read(node, "place.touch_links", std::vector<std::string>{"link_6"});
  settings.storage_contact_objects =
      read(node, "place.storage_contact_objects", std::vector<std::string>{});
  return settings;
}

PlaceTarget PlacePlanner::inspectTarget(const Settings &settings)
{
  auto &runtime = runtime_;
  target_.checkFreshJoints();
  const bool attached = runtime.energy_->attached();
  {
    std::lock_guard<std::mutex> lock(runtime.state_mutex_);
    runtime.status_.object_attached = attached;
  }
  feedback_.publishStatus();
  const auto held = runtime.energy_->attachedPose(settings.motion.robot.tip);
  runtime.owned_ = true;
  runtime.energy_->checkStorage(storedObjectId(settings.object_id),
                                settings.storage_contact_objects);
  PlaceTarget result;
  result.baseline = runtime.energy_->collisionMatrix();
  result.storage_tip = settings.storage_pose * held.inverse();
  result.storage_tcp = result.storage_tip * settings.motion.robot.tip_to_tcp;
  result.prestorage_tcp = result.storage_tcp;
  result.prestorage_tcp.translation() -= settings.storage_axis * settings.storage_distance;
  return result;
}

ExecutionPlan PlacePlanner::plan()
{
  using Status = engineer_msg::msg::TaskStatus;
  const auto settings = readSettings(node_, runtime_.robot_, runtime_.energy_->objectId());
  const auto target = inspectTarget(settings);
  auto &runtime = runtime_;
  feedback_.publishPreview(target.prestorage_tcp, target.storage_tcp, TaskKind::Place);
  auto main = createPlaceTask(node_.shared_from_this(), settings, target.storage_tip,
                              CollisionMatrix(target.baseline));
  main.task->init();
  feedback_.setStatus(Status::PLANNING, 0, "持矿存车：正在规划主任务");
  if (!solver_.solve(*main.task, settings.max_task_solutions) || main.task->solutions().empty())
  {
    std::ostringstream reason;
    main.task->explainFailure(reason);
    throw std::runtime_error("持矿存车规划失败: " + reason.str());
  }
  std::string rejected;
  for (const auto &candidate : main.task->solutions())
  {
    if (runtime.session.cancel_requested)
      throw std::runtime_error("规划已取消");
    moveit_task_constructor_msgs::msg::Solution serialized;
    if (!solver_.serializeExecutable(*candidate, serialized, rejected))
      continue;
    ExecutionPlan result;
    result.kind = TaskKind::Place;
    result.preview.model_id = main.task->getRobotModel()->getName();
    solver_.appendExecutionStages(result, main, *candidate);
    solver_.appendPreview(result, serialized);
    result.policy = makeExecution(runtime, settings.object_id);
    result.tasks.push_back(std::move(main.task));
    return result;
  }
  throw std::runtime_error("持矿存车候选解均不可执行：" + rejected);
}
} // namespace engineer_mtc::place
