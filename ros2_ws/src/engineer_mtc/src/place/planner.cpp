#include "engineer_mtc/place/planner.hpp"
#include "engineer_mtc/place/task.hpp"
#include "engineer_mtc/place/execution.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/task_planner.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/storage.h>
#include <sstream>

namespace engineer_mtc::place
{
PlaceTarget PlacePlanner::inspectTarget()
{
  auto &runtime = runtime_;
  target_.checkFreshJoints();
  const bool attached = runtime.energy_->attached();
  {
    std::lock_guard<std::mutex> lock(runtime.state_mutex_);
    runtime.status_.object_attached = attached;
  }
  feedback_.publishStatus();
  const auto held = runtime.energy_->attachedPose(runtime.settings_.tip);
  runtime.owned_ = true;
  runtime.energy_->checkStorage(storedObjectId(runtime.settings_.object_id),
                                runtime.settings_.storage_contact_objects);
  PlaceTarget result;
  result.baseline = runtime.energy_->collisionMatrix();
  const auto storage_energy = xyzRpyTransform(node_.get_parameter("storage_xyz").as_double_array(),
                                              node_.get_parameter("storage_rpy").as_double_array());
  result.storage_tip = storage_energy * held.inverse();
  result.storage_tcp = result.storage_tip * runtime.settings_.tip_to_tcp;
  result.prestorage_tcp = result.storage_tcp;
  result.prestorage_tcp.translation() -=
      runtime.settings_.storage_axis * runtime.settings_.storage_distance;
  return result;
}

ExecutionPlan PlacePlanner::plan()
{
  using Status = engineer_msg::msg::PickStatus;
  const auto target = inspectTarget();
  auto &runtime = runtime_;
  feedback_.publishPreview(target.prestorage_tcp, target.storage_tcp, true);
  auto main = createPlaceTask(node_.shared_from_this(), runtime.settings_, target.storage_tip,
                              CollisionMatrix(target.baseline));
  main.task->init();
  feedback_.setStatus(Status::PLANNING, 0, "持矿存车：正在规划主任务");
  if (!common_.solve(*main.task, 8) || main.task->solutions().empty())
  {
    std::ostringstream reason;
    main.task->explainFailure(reason);
    throw std::runtime_error("持矿存车规划失败: " + reason.str());
  }
  std::string rejected;
  for (const auto &candidate : main.task->solutions())
  {
    if (runtime.cancel_requested_)
      throw std::runtime_error("规划已取消");
    moveit_task_constructor_msgs::msg::Solution serialized;
    if (!common_.serializeExecutable(*candidate, serialized, rejected))
      continue;
    ExecutionPlan result;
    result.kind = TaskKind::Place;
    result.preview.model_id = main.task->getRobotModel()->getName();
    common_.appendExecutionStages(result, main, *candidate);
    common_.appendPreview(result, serialized);
    result.policy = makeExecution(runtime);
    result.tasks.push_back(std::move(main.task));
    return result;
  }
  throw std::runtime_error("持矿存车候选解均不可执行：" + rejected);
}
} // namespace engineer_mtc::place
