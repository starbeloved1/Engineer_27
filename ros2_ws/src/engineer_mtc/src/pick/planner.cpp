#include "engineer_mtc/pick/planner.hpp"
#include "engineer_mtc/node/parameters.hpp"
#include "engineer_mtc/pick/task.hpp"
#include "engineer_mtc/pick/execution.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/shared/mtc_solver.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/storage.h>
#include <sstream>
#include <limits>
#include <optional>

namespace engineer_mtc::pick
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot, const std::string &object_id)
{
  using namespace parameters;
  Settings settings;
  settings.motion = motion(node, "pick", robot);
  settings.object_to_tcp = xyzRpyTransform(
      read(node, "pick.object_to_tcp_xyz", std::vector<double>{0., 0., 0.}),
      read(node, "pick.object_to_tcp_rpy", std::vector<double>{0., 0., 0.}));
  settings.approach_axis = axis(node, "pick.approach_axis", {1, 0, 0});
  settings.pregrasp_distance = positive(node, "pick.pregrasp_distance", .07);
  settings.max_ik_solutions = count(node, "pick.max_ik_solutions", 20);
  settings.max_task_solutions = count(node, "pick.max_task_solutions", 20);
  settings.extraction_axis = axis(node, "pick.extraction_axis", {0., 0., -1.});
  settings.extraction_distance = positive(node, "pick.extraction_distance", .10);
  settings.object_id = object_id;
  settings.touch_links = read(node, "pick.touch_links", std::vector<std::string>{"link_6"});
  if (!read(node, "pick.include_approach", true))
    throw std::invalid_argument("外部取矿要求 pick.include_approach=true");
  return settings;
}

TargetSettings readTargetSettings(rclcpp::Node &node)
{
  using namespace parameters;
  TargetSettings settings;
  settings.detection_topic = read(node, "pick.detection_topic", std::string("/vision/yolo/detections"));
  settings.detection_max_age = positive(node, "pick.detection_max_age", 2.0);
  if (settings.detection_topic.empty())
    throw std::invalid_argument("pick.detection_topic 不能为空");
  settings.pose_topic = read(node, "pick.pose_topic", std::string("/vision/icp/object_poses"));
  settings.index = read(node, "pick.target_index", 0);
  settings.average_samples = read(node, "pick.target_average_samples", 5);
  settings.max_age = positive(node, "pick.max_target_age", 3.0);
  settings.average_max_age = positive(node, "pick.target_average_max_age", 5.0);
  if (settings.index < 0 || settings.average_samples < 1 || settings.average_samples > 100)
    throw std::invalid_argument(
        "pick.target_index 须非负，pick.target_average_samples 须在 1 到 100 之间");
  return settings;
}

ExecutionPlan PickPlanner::plan(bool manual, const geometry_msgs::msg::PoseStamped *fixed)
{
  using Status = engineer_msg::msg::TaskStatus;
  const auto settings = readSettings(node_, runtime_.robot_, runtime_.energy_->objectId());
  if (runtime_.energy_->attached())
    throw std::runtime_error("矿仍附着，不能用新目标覆盖；先处理当前持物状态");
  if (runtime_.contact_state_needs_review_)
    throw std::runtime_error("上次接触动作中断，请先确认矿和场景状态");
  if (fixed) target_.checkFreshJoints();
  const auto target = fixed ? *fixed : target_.selectTarget(manual);
  std::optional<GraspTargets> pick_targets = computeGraspTargets(
      target_.targetInBase(target), settings.object_to_tcp, settings.motion.robot.tip_to_tcp,
      settings.approach_axis, settings.pregrasp_distance);
  const auto &targets = *pick_targets;
  runtime_.owned_ = true;
  {
    std::lock_guard<std::mutex> l(runtime_.scene_mutex_);
    if (!runtime_.energy_->put(targets.object_base))
      throw std::runtime_error("添加矿到场景失败");
  }
  {
    std::lock_guard<std::mutex> l(runtime_.state_mutex_);
    runtime_.status_.target_valid = true;
    runtime_.status_.object_attached = false;
    runtime_.preview_visible_ = true;
  }
  feedback_.publishTargets(targets, target.header.stamp);
  feedback_.publishPreview(targets.pregrasp_tip_base * settings.motion.robot.tip_to_tcp,
                           targets.grasp_tcp_base, TaskKind::Pick);
  const CollisionMatrix baseline(runtime_.energy_->collisionMatrix());
  auto main = createPregraspTask(node_.shared_from_this(), settings, targets, baseline);
  main.task->init();
  feedback_.setStatus(Status::PLANNING, 0, "外部取矿：正在规划主任务");
  if (!solver_.solve(*main.task, settings.max_task_solutions) || main.task->solutions().empty())
  {
    if (const auto *ik = main.task->findChild("stage_1: pregrasp/pregrasp IK"))
      for (const auto &candidate : ik->solutions())
      {
        std::vector<double> q;
        candidate->start()->scene()->getCurrentState().copyJointGroupPositions(
            settings.motion.robot.group, q);
        std::ostringstream values;
        for (double x : q)
          values << x << " ";
        RCLCPP_WARN(node_.get_logger(), "pregrasp IK candidate: %s", values.str().c_str());
      }
    std::ostringstream reason;
    main.task->explainFailure(reason);
    throw std::runtime_error("外部取矿规划失败: " + reason.str());
  }
  BuiltTask selected_tail_task;
  moveit_task_constructor_msgs::msg::Solution serialized, serialized_tail;
  moveit::task_constructor::SolutionBaseConstPtr selected, selected_tail;
  double selected_cost = std::numeric_limits<double>::infinity();
  size_t complete_pick_candidates = 0;
  std::string rejected;
  size_t candidate_index = 0;
  for (const auto &candidate : main.task->solutions())
  {
    ++candidate_index;
    RCLCPP_INFO(node_.get_logger(), "候选 %zu/%zu：开始序列化和轨迹检查", candidate_index,
                main.task->solutions().size());
    if (runtime_.session.cancel_requested)
      throw std::runtime_error("规划已取消");
    moveit_task_constructor_msgs::msg::Solution candidate_message;
    if (!solver_.serializeExecutable(*candidate, candidate_message, rejected))
      continue;
    // 为每个预抓取末态独立规划抓取和拉出，按两份轨迹的总代价选解
    feedback_.setStatus(Status::PLANNING, 0,
                        "抓取拔出候选 " + std::to_string(candidate_index) + "/" +
                            std::to_string(main.task->solutions().size()));
    RCLCPP_INFO(node_.get_logger(), "候选 %zu：创建抓取和拔出任务", candidate_index);
    auto tail = createPickTailTask(node_.shared_from_this(), settings, *pick_targets,
                                   candidate->end()->scene());
    tail.task->init();
    RCLCPP_INFO(node_.get_logger(), "候选 %zu：开始抓取和拔出规划", candidate_index);
    if (!solver_.solve(*tail.task, settings.max_task_solutions) || tail.task->solutions().empty())
    {
      std::ostringstream reason;
      tail.task->explainFailure(reason);
      rejected = "接近夹紧或拉出规划失败: " + reason.str();
      continue;
    }
    RCLCPP_INFO(node_.get_logger(), "候选 %zu：抓取和拔出规划完成，%zu 个解", candidate_index,
                tail.task->solutions().size());
    for (const auto &tail_candidate : tail.task->solutions())
    {
      moveit_task_constructor_msgs::msg::Solution tail_message;
      RCLCPP_INFO(node_.get_logger(), "候选 %zu：开始抓取和拔出轨迹检查", candidate_index);
      if (!solver_.serializeExecutable(*tail_candidate, tail_message, rejected))
        continue;
      ++complete_pick_candidates;
      const double cost = candidate->cost() + tail_candidate->cost();
      if (cost < selected_cost)
      {
        serialized = std::move(candidate_message);
        serialized_tail = std::move(tail_message);
        selected = candidate;
        selected_tail = tail_candidate;
        RCLCPP_INFO(node_.get_logger(), "候选 %zu：更新最优解，释放旧候选任务", candidate_index);
        selected_tail_task = std::move(tail);
        RCLCPP_INFO(node_.get_logger(), "候选 %zu：最优解更新完成", candidate_index);
        selected_cost = cost;
      }
      break;
    }
    RCLCPP_INFO(node_.get_logger(), "候选 %zu：开始清理未选中的任务", candidate_index);
    tail = BuiltTask{};
    RCLCPP_INFO(node_.get_logger(), "候选 %zu：清理完成", candidate_index);
  }

  if (runtime_.session.cancel_requested)
    throw std::runtime_error("规划已取消");
  if (!selected)
    throw std::runtime_error("外部取矿候选解均不可执行：" + rejected);
  RCLCPP_INFO(node_.get_logger(), "外部取矿：找到 %zu 个完整解，选中代价 %.3f",
              complete_pick_candidates, selected_cost);
  ExecutionPlan result;
  result.kind = TaskKind::Pick;
  result.preview.model_id = main.task->getRobotModel()->getName();
  solver_.appendExecutionStages(result, main, *selected);
  solver_.appendExecutionStages(result, selected_tail_task, *selected_tail);
  solver_.appendPreview(result, serialized);
  solver_.appendPreview(result, serialized_tail);
  result.policy = makeExecution(runtime_);
  result.tasks.push_back(std::move(main.task));
  result.tasks.push_back(std::move(selected_tail_task.task));
  return result;
}
} // namespace engineer_mtc::pick
