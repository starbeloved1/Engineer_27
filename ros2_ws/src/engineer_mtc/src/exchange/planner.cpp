#include "engineer_mtc/exchange/planner.hpp"
#include "engineer_mtc/exchange/execution.hpp"
#include "engineer_mtc/node/parameters.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/shared/mtc_solver.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/storage.h>
#include <limits>
#include <sstream>

namespace engineer_mtc::exchange
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot)
{
  using namespace parameters;
  Settings settings;
  settings.motion = motion(node, "exchange", robot);
  settings.object_to_tcp =
      xyzRpyTransform(read(node, "exchange.object_to_tcp_xyz", std::vector<double>{0., 0., .10}),
                      read(node, "exchange.object_to_tcp_rpy", std::vector<double>{0., 0., 0.}));
  settings.approach_axis = axis(node, "exchange.approach_axis", {1., 0., 0.});
  settings.pregrasp_distance = positive(node, "exchange.pregrasp_distance", .12);
  settings.max_ik_solutions = count(node, "exchange.max_ik_solutions", 20);
  settings.max_task_solutions = count(node, "exchange.max_task_solutions", 20);
  return settings;
}

TargetSettings readTargetSettings(rclcpp::Node &node)
{
  using namespace parameters;
  TargetSettings settings;
  settings.pose_topic = read(node, "exchange.pose_topic", std::string("/pose_solver/object_poses"));
  settings.index = read(node, "exchange.target_index", 0);
  settings.average_samples = read(node, "exchange.target_average_samples", 5);
  settings.max_age = positive(node, "exchange.max_target_age", 1.5);
  settings.average_max_age = positive(node, "exchange.target_average_max_age", 5.);
  if (settings.index < 0 || settings.average_samples < 1 || settings.average_samples > 100)
    throw std::invalid_argument(
        "exchange.target_index 须非负，exchange.target_average_samples 须在 1 到 100 之间");
  return settings;
}

ExecutionPlan ExchangePlanner::plan()
{
  using Status = engineer_msg::msg::TaskStatus;
  const auto settings = readSettings(node_, runtime_.robot_);
  if (runtime_.energy_->attached())
    throw std::runtime_error("矿仍附着，不能开始兑矿抓柱；先处理当前持物状态");
  if (runtime_.contact_state_needs_review_)
    throw std::runtime_error("上次接触动作中断，请先确认目标和场景状态");
  const auto target = target_.selectExchangeTarget();
  const auto targets = computeGraspTargets(target_.targetInBase(target), settings.object_to_tcp,
                                           settings.motion.robot.tip_to_tcp, settings.approach_axis,
                                           settings.pregrasp_distance);
  target_.clearPickPreview();
  runtime_.owned_ = true;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    runtime_.status_.target_valid = true;
    runtime_.status_.object_attached = false;
  }
  feedback_.publishTargets(targets, target.header.stamp);
  feedback_.publishPreview(targets.pregrasp_tip_base * settings.motion.robot.tip_to_tcp,
                           targets.grasp_tcp_base, TaskKind::Exchange);
  auto main = createPregraspTask(node_.shared_from_this(), settings, targets);
  main.task->init();
  feedback_.setStatus(Status::PLANNING, 0, "兑矿：正在规划预抓取 Task");
  if (!solver_.solve(*main.task, settings.max_task_solutions) || main.task->solutions().empty())
  {
    std::ostringstream reason;
    main.task->explainFailure(reason);
    throw std::runtime_error("兑矿预抓取规划失败：" + reason.str());
  }

  BuiltTask selected_grasp_task;
  moveit_task_constructor_msgs::msg::Solution serialized, serialized_grasp;
  moveit::task_constructor::SolutionBaseConstPtr selected, selected_grasp;
  double selected_cost = std::numeric_limits<double>::infinity();
  std::string rejected;
  size_t candidate_index = 0;
  // 同 pick：逐个预抓取候选尝试后续 Task，只有两段完整解才参加总代价比较。
  for (const auto &candidate : main.task->solutions())
  {
    if (runtime_.session.cancel_requested)
      throw std::runtime_error("规划已取消");
    ++candidate_index;
    moveit_task_constructor_msgs::msg::Solution candidate_message;
    if (!solver_.serializeExecutable(*candidate, candidate_message, rejected))
      continue;
    feedback_.setStatus(Status::PLANNING, 0,
                        "兑矿前进夹紧候选 " + std::to_string(candidate_index) + "/" +
                            std::to_string(main.task->solutions().size()));
    auto grasp =
        createGraspTask(node_.shared_from_this(), settings, targets, candidate->end()->scene());
    grasp.task->init();
    if (!solver_.solve(*grasp.task, settings.max_task_solutions) || grasp.task->solutions().empty())
    {
      std::ostringstream reason;
      grasp.task->explainFailure(reason);
      rejected = "前进夹紧规划失败：" + reason.str();
      continue;
    }
    for (const auto &grasp_candidate : grasp.task->solutions())
    {
      moveit_task_constructor_msgs::msg::Solution grasp_message;
      if (!solver_.serializeExecutable(*grasp_candidate, grasp_message, rejected))
        continue;
      const double cost = candidate->cost() + grasp_candidate->cost();
      if (cost < selected_cost)
      {
        serialized = std::move(candidate_message);
        serialized_grasp = std::move(grasp_message);
        selected = candidate;
        selected_grasp = grasp_candidate;
        selected_grasp_task = std::move(grasp);
        selected_cost = cost;
      }
      break;
    }
  }
  if (runtime_.session.cancel_requested)
    throw std::runtime_error("规划已取消");
  if (!selected)
    throw std::runtime_error("兑矿候选解均不可执行：" + rejected);

  ExecutionPlan result;
  result.kind = TaskKind::Exchange;
  result.required_mode = 3;
  result.preview.model_id = main.task->getRobotModel()->getName();
  solver_.appendExecutionStages(result, main, *selected);
  solver_.appendExecutionStages(result, selected_grasp_task, *selected_grasp);
  solver_.appendPreview(result, serialized);
  solver_.appendPreview(result, serialized_grasp);
  result.policy = makeExecution(runtime_);
  result.tasks.push_back(std::move(main.task));
  result.tasks.push_back(std::move(selected_grasp_task.task));
  RCLCPP_INFO(node_.get_logger(), "兑矿：选中两 Task 完整解，总代价 %.3f", selected_cost);
  return result;
}
} // namespace engineer_mtc::exchange
