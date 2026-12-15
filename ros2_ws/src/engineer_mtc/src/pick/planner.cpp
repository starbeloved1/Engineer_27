#include "engineer_mtc/shared/planning_resources.hpp"
#include "engineer_mtc/pick/search_policy.hpp"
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
#include <map>
#include "engineer_mtc/pick/grasp_candidates.hpp"

namespace engineer_mtc::pick
{
Settings readSettings(rclcpp::Node &node, const RobotSettings &robot, const std::string &object_id)
{
  using namespace parameters;
  Settings settings;
  settings.motion = motion(node, "pick", robot);
  settings.object_to_tcp =
      xyzRpyTransform(read(node, "pick.object_to_tcp_xyz", std::vector<double>{0., 0., 0.}),
                      read(node, "pick.object_to_tcp_rpy", std::vector<double>{0., 0., 0.}));
  settings.approach_axis = axis(node, "pick.approach_axis", {1, 0, 0});
  settings.pregrasp_distance = positive(node, "pick.pregrasp_distance", .12);
  settings.max_ik_solutions = count(node, "pick.max_ik_solutions", 20);
  settings.max_pick_candidates = count(node, "pick.max_pick_candidates", 20);
  settings.paths_per_ik = count(node, "pick.paths_per_ik", 2);
  settings.half_angle = read(node, "pick.approach_half_angle_deg", 30.);
  settings.angle_step = positive(node, "pick.approach_step_deg", 10., 90.);
  if (!std::isfinite(settings.half_angle) || settings.half_angle < 0 || settings.half_angle >= 90 ||
      settings.half_angle / settings.angle_step > 90)
    throw std::invalid_argument("多矿半角须在 [0,90) 内，单侧最多 90 步");
  settings.total_timeout = positive(node, "pick.planning_total_timeout", 7.);
  settings.first_timeout = positive(node, "pick.first_pick_timeout", 5.);
  settings.early_stop = read(node, "pick.first_pick_early_stop", true);
  settings.details = read(node, "pick.record_candidate_details", true);
  settings.minimum = count(node, "pick.min_pick_candidates", 8);
  settings.stagnation = count(node, "pick.stagnation_rounds", 2);
  settings.improvement = positive(node, "pick.min_cost_improvement", .02, 1.);
  settings.jump_threshold = positive(node, "pick.jump_threshold", 2.5);
  settings.max_joint_step_deg = positive(node, "pick.max_joint_step_deg", 10., 180.);
  settings.extraction_axis = axis(node, "pick.extraction_axis", {0., 0., -1.});
  settings.extraction_distance = positive(node, "pick.extraction_distance", .15);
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
  settings.detection_max_age = positive(node, "pick.detection_max_age", 1.0);
  if (settings.detection_topic.empty())
    throw std::invalid_argument("pick.detection_topic 不能为空");
  settings.pose_topic = read(node, "pick.pose_topic", std::string("/vision/icp/object_poses"));
  settings.index = read(node, "pick.target_index", 0);
  settings.average_samples = read(node, "pick.target_average_samples", 5);
  settings.max_age = positive(node, "pick.max_target_age", 2.0);
  settings.average_max_age = positive(node, "pick.target_average_max_age", 5.0);
  if (settings.index < 0 || settings.average_samples < 1 || settings.average_samples > 100)
    throw std::invalid_argument(
        "pick.target_index 须非负，pick.target_average_samples 须在 1 到 100 之间");
  return settings;
}

ExecutionPlan PickPlanner::plan(bool manual)
{
  const auto pose = target_.selectTarget(manual);
  auto input = capture(node_, runtime_, target_, pose);
  auto result = solvePick(node_, solver_, std::move(input),
      [&] { return runtime_.session.cancel_requested.load(); },
      [&](const Diagnostics &d) { runtime_.diagnostics_pub_->publish(d); });
  return adopt(runtime_, feedback_, std::move(result), pose.header.stamp);
}

using Clock = std::chrono::steady_clock;
static double seconds(Clock::time_point start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}

PlanningInput capture(rclcpp::Node &node, MtcRuntime &runtime, TargetProcessor &target,
                      const geometry_msgs::msg::PoseStamped &pose)
{
  if (runtime.contact_state_needs_review_)
    throw std::runtime_error("上次接触动作中断，请先确认矿和场景状态");
  PlanningInput input;
  input.settings = readSettings(node, runtime.robot_, runtime.energy_->objectId());
  auto &stats = input.stats;
  stats.plan_attempt = 1;
  {
    std::lock_guard<std::mutex> lock(runtime.state_mutex_);
    const auto &status = runtime.status_;
    stats.task_id = status.task_id;
    stats.vision_token = status.vision_token;
    stats.pick_index = status.pick_index;
    stats.target_id = status.target_id;
  }
  const auto start = Clock::now();
  input.energy = runtime.energy_->objectAt(target.targetInBase(pose));
  input.scene = std::make_shared<Scene>(runtime.energy_->snapshot());
  target.checkFreshJoints();
  {
    std::lock_guard<std::mutex> lock(runtime.input_mutex_);
    input.joints = *runtime.joints_;
  }
  stats.snapshot_seconds = seconds(start);
  return input;
}

ExecutionPlan adopt(MtcRuntime &runtime, MtcFeedback &feedback, PlanningResult result,
                    const builtin_interfaces::msg::Time &stamp)
{
  if (runtime.session.cancel_requested) throw std::runtime_error("规划已取消");
  runtime.owned_ = true;
  {
    std::lock_guard<std::mutex> lock(runtime.scene_mutex_);
    if (!runtime.energy_->put(result.targets.object_base))
      throw std::runtime_error("更新活动矿场景失败");
  }
  {
    std::lock_guard<std::mutex> lock(runtime.state_mutex_);
    runtime.status_.target_valid = true;
    runtime.status_.object_attached = false;
    runtime.preview_visible_ = true;
  }
  feedback.publishTargets(result.targets, stamp);
  feedback.publishPreview(result.targets.pregrasp_tip_base * runtime.robot_.tip_to_tcp,
                          result.targets.grasp_tcp_base, TaskKind::Pick);
  result.plan.policy = makeExecution(runtime);
  return std::move(result.plan);
}

PlanningResult solvePick(rclcpp::Node &node_, MtcSolver &solver_, PlanningInput input,
                         std::function<bool()> canceled,
                         std::function<void(const Diagnostics &)> report)
{
  const auto &settings = input.settings;
  const auto node = node_.shared_from_this();
  auto &stats = input.stats;
  const bool first = stats.pick_index == 1;
  SearchPolicy policy;
  policy.timeout = first ? settings.first_timeout : settings.total_timeout;
  policy.early = first && settings.early_stop;
  policy.minimum = settings.minimum;
  policy.stagnation = settings.stagnation;
  policy.improvement = settings.improvement;
  stats.time_budget = policy.timeout;
  stats.candidate_details = settings.details;
  stats.resource_init_seconds = settings.motion.robot.resources->init_seconds;
  const auto start = Clock::now();
  auto elapsed = [&] { return seconds(start) + stats.snapshot_seconds; };
  auto remaining = [&] { return policy.timeout - elapsed(); };
  std::vector<Direction> angles;
  decltype(stats.paths) rows;
  auto counts = [&](const Direction &d) -> auto& { return stats.by_direction.at(&d - angles.data()); };
  std::map<std::string, size_t> failures;
  std::map<std::string, std::string> examples;
  std::shared_ptr<TailReport> diagnostic_report;
  double diagnostic_angle = 0.;
  size_t diagnostic_index = 0;
  auto example = [&](const std::string& category, double angle, size_t index, const std::string& detail)
  {
    if (examples.count(category)) return;
    std::ostringstream line;
    line << category << " · " << angle << "° · IK " << index << " · " << detail.substr(0, 2400);
    examples.emplace(category, line.str());
  };
  auto publish = [&](bool final = false)
  {
    const auto before = Clock::now();
    stats.final_report = final;
    stats.effective_rounds = policy.effective;
    stats.stagnation_count = policy.stalled;
    if (final && settings.details) stats.paths = std::move(rows);
    stats.budget_overrun_seconds = std::max(0., -remaining());
    stats.header.stamp = node_.now();
    stats.header.frame_id = settings.motion.robot.base_frame;
    stats.elapsed = elapsed();
    std::ostringstream summary;
    for (const auto &[reason, count] : failures)
      summary << reason << "×" << count << " ";
    stats.failures = summary.str();
    stats.examples.clear();
    for (const auto& entry : examples) stats.examples.push_back(entry.second);
    stats.diagnostic_seconds += seconds(before);
    const auto publishing = Clock::now();
    report(stats);
    stats.diagnostic_seconds += seconds(publishing);
  };
  auto active = [&]
  {
    if (canceled() || !rclcpp::ok())
      throw std::runtime_error("规划已取消");
    return remaining() > .001 && stats.candidates < settings.max_pick_candidates;
  };
  auto solve = [&](mtc::Task &task)
  {
    if (!active())
      return false;
    const auto before = Clock::now();
    task.init();
    stats.task_init_seconds += seconds(before);
    if (!active())
      return false;
    task.setTimeout(remaining());
    return solver_.solve(task, 1) && !task.solutions().empty();
  };
  try
  {
    angles = directions(settings, poseTransform(input.energy.pose), stats.pick_index != 0);
    stats.directions = angles.size();
    stats.by_direction.resize(angles.size());
    for (const auto &d : angles) counts(d).angle_deg = d.degrees;
    const auto setup = Clock::now();
    const auto model = settings.motion.robot.resources->model;
    auto initial = planning_scene::PlanningScene::clone(settings.motion.robot.resources->empty_scene);
    if (!initial->setPlanningSceneMsg(*input.scene) || !initial->processCollisionObjectMsg(input.energy))
      throw std::runtime_error("构建独立取矿场景失败");
    auto &current = initial->getCurrentStateNonConst();
    const auto &joints = input.joints;
    for (const auto &name : model->getVariableNames())
    {
      const auto it = std::find(joints.name.begin(), joints.name.end(), name);
      const size_t i = it - joints.name.begin();
      if (it == joints.name.end() || i >= joints.position.size() || !std::isfinite(joints.position[i]))
        throw std::runtime_error("缺少关节反馈 " + name);
      current.setVariablePosition(name, joints.position[i]);
    }
    current.zeroVelocities();
    current.update();
    stats.scene_update_seconds = seconds(setup);
    const auto &state = initial->getCurrentState();
    const auto *group = state.getJointModelGroup(settings.motion.robot.group);
    using Message = moveit_task_constructor_msgs::msg::Solution;
    struct Feasible
    {
      Direction *direction;
      size_t index;
      BuiltTask tail;
      Message serialized;
      double max_step;
      std::vector<std::vector<double>> paths;
    };
    std::vector<Feasible> valid;
    BuiltTask best;
    Message best_message;
    size_t winner = 0;
    std::string why;
    auto validate = [&](Direction &d)
    {
      const auto index = d.states.size() - 1;
      auto start_scene = initial->diff();
      start_scene->setCurrentState(d.states[index]);
      collision_detection::CollisionRequest request;
      request.contacts = true;
      request.max_contacts = 8;
      collision_detection::CollisionResult contacts;
      start_scene->checkCollision(request, contacts);
      for (const auto &pair : contacts.contacts)
        RCLCPP_DEBUG(node_.get_logger(), "base ACM angle=%.1f IK=%zu %s/%s depth=%.5f", d.degrees, index,
                    pair.first.first.c_str(), pair.first.second.c_str(), pair.second.front().depth);
      if (!contacts.contacts.empty() && !examples.count("基础碰撞矩阵接触"))
      {
        const auto& pair = *contacts.contacts.begin();
        std::ostringstream detail;
        detail << pair.first.first << " / " << pair.first.second << " · "
               << pair.second.front().depth * 1000 << " mm";
        example("基础碰撞矩阵接触", d.degrees, index, detail.str());
      }
      auto report = std::make_shared<TailReport>();
      const auto created = Clock::now();
      auto tail = createPickTailTask(node, settings, d.targets, start_scene, report);
      stats.task_create_seconds += seconds(created);
      const bool ok = solve(*tail.task);
      if (report->approached)
      {
        ++stats.approach_ok;
        ++counts(d).approach_ok;
      }
      if (!ok)
      {
        if (report->failure_state &&
            (!diagnostic_report || (report->approached && !diagnostic_report->approached)))
        {
          diagnostic_report = report;
          diagnostic_angle = d.degrees;
          diagnostic_index = index;
        }
        if (!report->failure.empty())
          why = report->failure;
        else
        {
          std::ostringstream reason;
          tail.task->explainFailure(reason);
          why = reason.str();
        }
        const std::string category = why.find("jump") != std::string::npos ? "跳变"
                   : report->approached                  ? "夹紧或拔离"
                                                         : "接近";
        ++failures[category];
        example(category, d.degrees, index, why);
        RCLCPP_DEBUG(node_.get_logger(), "angle=%.1f IK=%zu tail rejected: %s", d.degrees, index,
                    why.c_str());
        return;
      }
      ++stats.extract_ok;
      ++counts(d).extract_ok;
      Message msg;
      if (!solver_.serializeExecutable(*tail.task->solutions().front(), msg, why))
      {
        ++failures["后续轨迹范围"];
        example("后续轨迹范围", d.degrees, index, why);
        return;
      }
      valid.push_back({&d, index, std::move(tail), std::move(msg), report->max_step_deg, {}});
    };
    auto connect = [&](size_t id)
    {
      auto &c = valid[id];
      const auto &q = c.direction->states[c.index];
      auto limited = settings;
      limited.motion.planning_time = std::min(settings.motion.planning_time, remaining());
      const auto created = Clock::now();
      auto path = createPregraspTask(node, limited, initial, q);
      stats.task_create_seconds += seconds(created);
      ++stats.ompl_attempts;
      ++counts(*c.direction).ompl_attempts;
      if (!solve(*path.task))
      {
        ++failures["OMPL"];
        std::ostringstream reason;
        path.task->explainFailure(reason);
        why = reason.str();
        example("OMPL", c.direction->degrees, c.index, why);
        return;
      }
      if (remaining() <= 0.)
        return;
      ++stats.ompl_ok;
      ++counts(*c.direction).ompl_ok;
      const auto &main = *path.task->solutions().front();
      const auto &tail = *c.tail.task->solutions().front();
      const auto &end = main.end()->scene()->getCurrentState();
      const auto &begin = tail.start()->scene()->getCurrentState();
      const auto *gripper_group = state.getJointModelGroup(settings.motion.robot.gripper_group);
      const double arm_distance = end.distance(begin, group);
      const double gripper_distance = end.distance(begin, gripper_group);
      const bool end_attached = end.hasAttachedBody(settings.object_id);
      const bool begin_attached = begin.hasAttachedBody(settings.object_id);
      constexpr double arm_tolerance = 5e-3;
      constexpr double gripper_tolerance = 5e-5; // m，0.05 mm，可容纳一档夹爪反馈差。
      if (arm_distance > arm_tolerance || gripper_distance > gripper_tolerance ||
          end_attached || begin_attached)
      {
        ++failures["阶段衔接"];
        std::ostringstream detail;
        detail.precision(12);
        detail << "arm_distance=" << arm_distance << " limit=" << arm_tolerance
               << " gripper_distance=" << gripper_distance << " limit=" << gripper_tolerance
               << " attached=" << end_attached << "/"
               << begin_attached;
        for (const auto *checked : {group, gripper_group})
          for (const auto &name : checked->getVariableNames())
            detail << " " << name << "=" << end.getVariablePosition(name) << "->"
                   << begin.getVariablePosition(name);
        example("阶段衔接", c.direction->degrees, c.index, detail.str());
        RCLCPP_DEBUG(node_.get_logger(), "pregrasp/tail mismatch angle=%.1f IK=%zu %s",
                     c.direction->degrees, c.index, detail.str().c_str());
        return;
      }
      Message msg;
      if (!solver_.serializeExecutable(main, msg, why))
      {
        ++failures["预抓取轨迹范围"];
        example("预抓取轨迹范围", c.direction->degrees, c.index, why);
        return;
      }
      std::vector<double> signature;
      for (const auto &seg : msg.sub_trajectory)
        for (const auto &point : seg.trajectory.joint_trajectory.points)
          signature.insert(signature.end(), point.positions.begin(), point.positions.end());
      for (const auto &old : c.paths)
        if (std::equal(old.begin(), old.end(), signature.begin(), signature.end(),
                       [](double x, double y) { return std::abs(x - y) < 1e-6; }))
        {
          ++failures["重复路径"];
          return;
        }
      c.paths.push_back(std::move(signature));
      const double cost = main.cost() + tail.cost();
      if (!std::isfinite(cost))
      {
        ++failures["代价无效"];
        return;
      }
      ++stats.candidates;
      ++counts(*c.direction).candidates;
      RCLCPP_DEBUG(node_.get_logger(), "candidate=%u angle=%.1f IK=%zu path=%zu cost=%.4f + %.4f",
                  stats.candidates, c.direction->degrees, c.index, c.paths.size(), main.cost(),
                  tail.cost());
      const auto metric = Clock::now();
      auto &row = rows.emplace_back();
      row.id = stats.candidates;
      row.angle_deg = c.direction->degrees;
      row.ik_index = c.index;
      row.path_index = c.paths.size();
      row.pregrasp_cost = main.cost();
      row.tail_cost = tail.cost();
      row.cost = cost;
      row.max_step_deg = c.max_step;
      if (settings.details) travel(state, settings, msg, row);
      stats.diagnostic_seconds += seconds(metric);
      if (!stats.selected_id || cost < stats.cost)
      {
        if (!stats.selected_id) stats.first_solution_seconds = elapsed();
        stats.best_solution_seconds = elapsed();
        stats.selected_id = stats.candidates;
        stats.cost = cost;
        stats.angle_deg = c.direction->degrees;
        stats.max_step_deg = c.max_step;
        stats.joint_names = group->getVariableNames();
        winner = id;
        best = std::move(path);
        best_message = std::move(msg);
      }
    };
    bool converged = false;
    auto endRound = [&](unsigned previous) {
      ++stats.search_rounds;
      converged = policy.observe(previous, stats.candidates, stats.cost);
      publish();
    };
    // 每个方向首先尝试当前构型，再用不同种子搜索；只为通过后续验证的分支连接路径。
    for (unsigned round = 0; round < settings.max_ik_solutions && !converged && active(); ++round)
    {
      const auto previous = stats.candidates;
      const auto offset = valid.size();
      for (auto &d : angles)
      {
        if (!active())
          break;
        double before = elapsed();
        auto &direction = counts(d);
        ++direction.searches;
        const auto previous_total = stats.ik_total;
        const bool found =
            addIk(d, state, settings, round != 0, std::clamp(remaining(), .0001, .01), stats);
        direction.ik_total += stats.ik_total - previous_total;
        direction.ik_unique += found;
        stats.ik_seconds += elapsed() - before;
        if (!found || !active())
          continue;
        before = elapsed();
        validate(d);
        stats.tail_seconds += elapsed() - before;
      }
      for (size_t id = offset; id < valid.size() && active(); ++id)
      {
        const auto before = elapsed();
        connect(id);
        stats.ompl_seconds += elapsed() - before;
      }
      endRound(previous);
    }
    if (!stats.ik_unique)
      ++failures["无 IK"];
    for (unsigned attempt = 1; attempt < settings.paths_per_ik && !converged && active(); ++attempt)
    {
      const auto previous = stats.candidates;
      for (size_t id = 0; id < valid.size() && active(); ++id)
      {
        const auto before = elapsed();
        connect(id);
        stats.ompl_seconds += elapsed() - before;
      }
      endRound(previous);
    }
    if (canceled() || !rclcpp::ok()) throw std::runtime_error("规划已取消");
    stats.stop_reason = remaining() <= .001 ? "budget" :
                        stats.candidates >= settings.max_pick_candidates ? "candidate_limit" :
                        converged ? "converged" : "exhausted";
    if (remaining() <= .001)
      ++failures["预算用尽"];
    if (!best.task)
    {
      if (diagnostic_report && !canceled() && rclcpp::ok())
      {
        const auto before = Clock::now();
        try
        {
          example("IK失败复核", diagnostic_angle, diagnostic_index,
                  diagnoseIkFailure(*diagnostic_report, settings, canceled));
        }
        catch (const std::exception &error)
        {
          example("IK失败复核", diagnostic_angle, diagnostic_index,
                  std::string("diagnostic_error: ") + error.what());
        }
        stats.diagnostic_seconds += seconds(before);
      }
      std::ostringstream message;
      message << "取矿无完整解 ";
      for (const auto &[reason, count] : failures)
        message << reason << "×" << count << " ";
      throw std::runtime_error(message.str() + why);
    }
    auto &selected = valid[winner];
    auto &row = rows.at(stats.selected_id - 1);
    if (!settings.details)
    {
      const auto before = Clock::now();
      travel(state, settings, best_message, row);
      stats.diagnostic_seconds += seconds(before);
    }
    stats.joint_travel_rad = row.joint_travel_rad;
    stats.tcp_distance = row.tcp_distance;
    stats.tcp_length = row.tcp_length;
    stats.detour_ratio = row.detour_ratio;
    ExecutionPlan result;
    result.kind = TaskKind::Pick;
    result.preview.model_id = initial->getRobotModel()->getName();
    solver_.appendExecutionStages(result, best, *best.task->solutions().front());
    solver_.appendExecutionStages(result, selected.tail, *selected.tail.task->solutions().front());
    solver_.appendPreview(result, best_message);
    solver_.appendPreview(result, selected.serialized);
    result.tasks.push_back(std::move(best.task));
    result.tasks.push_back(std::move(selected.tail.task));
    publish(true);
    RCLCPP_INFO(node_.get_logger(),
                "pick selected #%u/%u angle=%.1f cost=%.4f tcp=%.3f/%.3f ratio=%.2f max_step=%.2f "
                "elapsed=%.3f %s",
                stats.selected_id, stats.candidates, stats.angle_deg, stats.cost, stats.tcp_length,
                stats.tcp_distance, stats.detour_ratio, stats.max_step_deg, stats.elapsed,
                stats.failures.c_str());
    return {std::move(result), selected.direction->targets};
  }
  catch (...)
  {
    if (canceled() || !rclcpp::ok()) stats.stop_reason = "canceled";
    else if (stats.stop_reason.empty()) stats.stop_reason = "error";
    if (!stats.final_report) publish(true);
    throw;
  }
}
} // namespace engineer_mtc::pick
