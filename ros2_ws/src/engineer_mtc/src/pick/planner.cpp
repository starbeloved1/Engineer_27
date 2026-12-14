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
  settings.total_timeout = positive(node, "pick.planning_total_timeout", 10.);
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

ExecutionPlan PickPlanner::plan(bool manual, const geometry_msgs::msg::PoseStamped *fixed)
{
  using Status = engineer_msg::msg::TaskStatus;
  const auto settings = readSettings(node_, runtime_.robot_, runtime_.energy_->objectId());
  if (runtime_.energy_->attached())
    throw std::runtime_error("矿仍附着，不能用新目标覆盖；先处理当前持物状态");
  if (runtime_.contact_state_needs_review_)
    throw std::runtime_error("上次接触动作中断，请先确认矿和场景状态");
  if (fixed)
    target_.checkFreshJoints();
  const auto target = fixed ? *fixed : target_.selectTarget(manual);
  const auto node = node_.shared_from_this();
  const auto object = target_.targetInBase(target);
  auto angles = directions(settings, object, fixed != nullptr);
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  auto elapsed = [&]
  {
    return std::chrono::duration<double>(Clock::now() - start).count();
  };
  auto remaining = [&]
  {
    return settings.total_timeout - elapsed();
  };
  engineer_msg::msg::PickDiagnostics stats;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    auto &status = runtime_.status_;
    stats.task_id = status.task_id;
    stats.vision_token = status.vision_token;
    stats.pick_index = status.pick_index;
    stats.target_id = status.target_id;
    status.target_valid = true;
    status.object_attached = false;
    runtime_.preview_visible_ = true;
  }
  stats.directions = angles.size();
  stats.by_direction.resize(angles.size());
  auto counts = [&](const Direction &d) -> auto& { return stats.by_direction.at(&d - angles.data()); };
  for (const auto &d : angles) counts(d).angle_deg = d.degrees;
  std::map<std::string, size_t> failures;
  std::map<std::string, std::string> examples;
  auto example = [&](const std::string& category, double angle, size_t index, const std::string& detail)
  {
    if (examples.count(category)) return;
    std::ostringstream line;
    line << category << " · " << angle << "° · IK " << index << " · " << detail.substr(0, 480);
    examples.emplace(category, line.str());
  };
  auto publish = [&]
  {
    stats.header.stamp = node_.now();
    stats.header.frame_id = settings.motion.robot.base_frame;
    stats.elapsed = elapsed();
    std::ostringstream summary;
    for (const auto &[reason, count] : failures)
      summary << reason << "×" << count << " ";
    stats.failures = summary.str();
    stats.examples.clear();
    for (const auto& entry : examples) stats.examples.push_back(entry.second);
    runtime_.diagnostics_pub_->publish(stats);
  };
  auto active = [&]
  {
    if (runtime_.session.cancel_requested || !rclcpp::ok())
      throw std::runtime_error("规划已取消");
    return remaining() > .001 && stats.candidates < settings.max_pick_candidates;
  };
  auto solve = [&](mtc::Task &task)
  {
    if (!active())
      return false;
    task.init();
    if (!active())
      return false;
    task.setTimeout(remaining());
    return solver_.solve(task, 1) && !task.solutions().empty();
  };
  auto preview = [&](const GraspTargets &targets)
  {
    feedback_.publishTargets(targets, target.header.stamp);
    feedback_.publishPreview(targets.pregrasp_tip_base * settings.motion.robot.tip_to_tcp,
                             targets.grasp_tcp_base, TaskKind::Pick);
  };
  try
  {
    runtime_.owned_ = true;
    {
      std::lock_guard<std::mutex> lock(runtime_.scene_mutex_);
      if (!runtime_.energy_->put(object))
        throw std::runtime_error("添加矿到场景失败");
    }
    preview(angles.front().targets);
    feedback_.setStatus(Status::PLANNING, 0, "取矿：采集关节和场景快照");
    auto snapshot = makeTask(node, settings.motion, "pick snapshot");
    snapshot->add(currentState());
    if (!solve(*snapshot))
      throw std::runtime_error(remaining() <= .001 ? "取矿规划预算在读取场景时用尽"
                                                   : "未获得取矿初始场景");
    const auto initial = snapshot->solutions().front()->end()->scene();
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
        RCLCPP_INFO(node_.get_logger(), "base ACM angle=%.1f IK=%zu %s/%s depth=%.5f", d.degrees, index,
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
      auto tail = createPickTailTask(node, settings, d.targets, start_scene, report);
      const bool ok = solve(*tail.task);
      if (report->approached)
      {
        ++stats.approach_ok;
        ++counts(d).approach_ok;
      }
      if (!ok)
      {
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
        RCLCPP_INFO(node_.get_logger(), "angle=%.1f IK=%zu tail rejected: %s", d.degrees, index,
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
      auto path = createPregraspTask(node, limited, initial, q);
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
      if (end.distance(begin, group) > 1e-3 ||
          end.distance(begin, state.getJointModelGroup(settings.motion.robot.gripper_group)) > 1e-5 ||
          end.hasAttachedBody(settings.object_id) || begin.hasAttachedBody(settings.object_id))
      {
        ++failures["阶段衔接"];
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
      RCLCPP_INFO(node_.get_logger(), "candidate=%u angle=%.1f IK=%zu path=%zu cost=%.4f + %.4f",
                  stats.candidates, c.direction->degrees, c.index, c.paths.size(), main.cost(),
                  tail.cost());
      auto &row = stats.paths.emplace_back();
      row.id = stats.candidates;
      row.angle_deg = c.direction->degrees;
      row.ik_index = c.index;
      row.path_index = c.paths.size();
      row.pregrasp_cost = main.cost();
      row.tail_cost = tail.cost();
      row.cost = cost;
      row.max_step_deg = c.max_step;
      travel(state, settings, msg, row);
      if (!stats.selected_id || cost < stats.cost)
      {
        stats.selected_id = stats.candidates;
        stats.cost = cost;
        stats.angle_deg = c.direction->degrees;
        stats.max_step_deg = c.max_step;
        stats.joint_names = group->getVariableNames();
        stats.joint_travel_rad = row.joint_travel_rad;
        stats.tcp_distance = row.tcp_distance;
        stats.tcp_length = row.tcp_length;
        stats.detour_ratio = row.detour_ratio;
        winner = id;
        best = std::move(path);
        best_message = std::move(msg);
      }
    };
    feedback_.setStatus(Status::PLANNING, 0, "取矿：轮询方向，验证接近和拔离后连接预抓取");
    // 每个方向首先尝试当前构型，再用不同种子搜索；只为通过后续验证的分支连接路径。
    for (unsigned round = 0; round < settings.max_ik_solutions && active(); ++round)
    {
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
      publish();
    }
    if (!stats.ik_unique)
      ++failures["无 IK"];
    for (unsigned attempt = 1; attempt < settings.paths_per_ik && active(); ++attempt)
      for (size_t id = 0; id < valid.size() && active(); ++id)
      {
        const auto before = elapsed();
        connect(id);
        stats.ompl_seconds += elapsed() - before;
      }
    if (remaining() <= .001)
      ++failures["预算用尽"];
    if (!best.task)
    {
      std::ostringstream message;
      message << "取矿无完整解 ";
      for (const auto &[reason, count] : failures)
        message << reason << "×" << count << " ";
      throw std::runtime_error(message.str() + why);
    }
    auto &selected = valid[winner];
    preview(selected.direction->targets);
    ExecutionPlan result;
    result.kind = TaskKind::Pick;
    result.preview.model_id = initial->getRobotModel()->getName();
    solver_.appendExecutionStages(result, best, *best.task->solutions().front());
    solver_.appendExecutionStages(result, selected.tail, *selected.tail.task->solutions().front());
    solver_.appendPreview(result, best_message);
    solver_.appendPreview(result, selected.serialized);
    result.policy = makeExecution(runtime_);
    result.tasks.push_back(std::move(best.task));
    result.tasks.push_back(std::move(selected.tail.task));
    // 求解器插件由加载模型的首个 Task 持有。
    result.tasks.push_back(std::move(snapshot));
    publish();
    RCLCPP_INFO(node_.get_logger(),
                "pick selected #%u/%u angle=%.1f cost=%.4f tcp=%.3f/%.3f ratio=%.2f max_step=%.2f "
                "elapsed=%.3f %s",
                stats.selected_id, stats.candidates, stats.angle_deg, stats.cost, stats.tcp_length,
                stats.tcp_distance, stats.detour_ratio, stats.max_step_deg, stats.elapsed,
                stats.failures.c_str());
    return result;
  }
  catch (...)
  {
    publish();
    throw;
  }
}
} // namespace engineer_mtc::pick
