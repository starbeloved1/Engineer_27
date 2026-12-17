#include "engineer_mtc/node/parameters.hpp"
#include "engineer_mtc/pick/planner.hpp"
#include "engineer_mtc/shared/energy_scene.hpp"
#include "engineer_mtc/shared/mtc_solver.hpp"
#include "engineer_mtc/shared/planning_resources.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/serialization.hpp>
#include <fstream>
#include <iostream>
#include <limits>
#include <iomanip>
#include <cmath>
#include <array>

namespace
{
using namespace engineer_mtc;
using Clock = std::chrono::steady_clock;
using Times = pick::PickTimes;

void writeReport(const std::string &prefix, const pick::Diagnostics &report)
{
  rclcpp::SerializedMessage data;
  rclcpp::Serialization<pick::Diagnostics>().serialize_message(&report, &data);
  std::ofstream out(prefix + ".cdr", std::ios::binary);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.write(reinterpret_cast<const char *>(data.get_rcl_serialized_message().buffer), data.size());
}

int run(const rclcpp::Node::SharedPtr &node)
{
  auto param = [&](const std::string &key) { return node->get_parameter(key); };
  RobotSettings robot;
  robot.group = param("robot.planning_group").as_string();
  robot.tip = param("robot.tip_link").as_string();
  robot.base_frame = param("robot.base_frame").as_string();
  robot.gripper_group = param("robot.gripper_group").as_string();
  robot.velocity_scale = parameters::positive(*node, "robot.velocity_scaling", robot.velocity_scale, 1.);
  robot.acceleration_scale = parameters::positive(*node, "robot.acceleration_scaling", robot.acceleration_scale, 1.);
  robot.tip_to_tcp = xyzRpyTransform(param("robot.tip_to_tcp_xyz").as_double_array(),
                                     param("robot.tip_to_tcp_rpy").as_double_array());
  auto started = Clock::now();
  robot.resources = std::make_shared<PlanningResources>(node);
  robot.resources->init_seconds = std::chrono::duration<double>(Clock::now()-started).count();
  // Inspect the loaded model. A YAML override alone is not proof that MoveIt used it.
  std::ofstream peaks("peaks.csv");
  peaks.exceptions(std::ios::badbit | std::ios::failbit);
  peaks << std::setprecision(15)
        << "run,pick,slot,stage,joint,model_v,model_a,scale_v,scale_a,limit_v,limit_a,peak_v,peak_a,travel_rad\n";
  auto scene = std::make_shared<pick::Scene>();
  robot.resources->empty_scene->getPlanningSceneMsg(*scene);
  const auto id = param("scene.object_id").as_string();
  auto path = param("scene.energy_urdf").as_string();
  if (path.empty())
    path = ament_index_cpp::get_package_share_directory("moveit_config") + "/energy/energy.urdf";
  auto model = EnergyScene::loadModel(path, id, robot.base_frame);
  TaskSession session;
  MtcSolver solver(session);
  const auto order = param("pick.pick_order").as_integer_array();
  auto settings = pick::readSettings(*node, robot, id);
  // Historical B04 experiments only. The live planner has no stage parameters.
  if (parameters::read(*node, "bench.stage_experiment", false))
  {
    auto scale = [&](const std::string &name) {
      const std::string prefix = "pick." + name + "_";
      return pick::Scaling{parameters::positive(*node, prefix + "velocity_scaling", robot.velocity_scale, 1.),
                           parameters::positive(*node, prefix + "acceleration_scaling", robot.acceleration_scale, 1.)};
    };
    settings.pregrasp = scale("pregrasp");
    settings.approach = scale("approach");
    settings.extract = scale("extract");
    settings.gripper = scale("gripper");
  }
  if (parameters::read(*node, "bench.legacy_gripper", false))
    settings.close_ns = 0;
  if (order.size() != 3 || !settings.details) throw std::runtime_error("需要三矿顺序及候选明细");
  for (int trial = 1; trial <= param("bench.repeat").as_int(); ++trial)
  {
    for (size_t i = 0; i < order.size(); ++i)
    {
      const auto prefix = std::to_string(trial) + "-" + std::to_string(i+1);
      pick::PlanningInput input;
      input.settings = settings;
      input.scene = scene;
      input.energy = model;
      auto &pose = input.energy.pose;
      const auto values = param("bench.pose" + std::to_string(order[i])).as_double_array();
      pose.position.x = values.at(0);
      pose.position.y = values.at(1);
      pose.position.z = values.at(2);
      pose.orientation.x = values.at(3);
      pose.orientation.y = values.at(4);
      pose.orientation.z = values.at(5);
      pose.orientation.w = values.at(6);
      input.joints.name = param("bench.names").as_string_array();
      input.joints.position = param("bench.start" + std::to_string(i)).as_double_array();
      input.stats.pick_index = i + 1;
      input.stats.target_id = order[i];
      input.stats.plan_attempt = 1;
      input.stats.planning_source = i ? pick::Diagnostics::BACKGROUND : pick::Diagnostics::FOREGROUND;
      std::map<unsigned, Times> durations;
      input.observe_candidate = [&](unsigned n, const Times &times) { durations[n] = times; };
      pick::Diagnostics final;
      pick::PlanningResult result;
      try
      {
        result = pick::solvePick(*node, solver, std::move(input), [] { return !rclcpp::ok(); },
            [&](const auto &d) { if (d.final_report) final = d; });
      }
      catch (const std::exception &e)
      {
        if (!final.final_report) throw;
        writeReport(prefix, final);
        std::ofstream(prefix + ".error") << e.what();
        break;  // same failure boundary as the three-pick workflow
      }
      writeReport(prefix, final);
      const auto &stages = result.plan.stages;
      if (stages.size() != 3) throw std::runtime_error("取矿阶段数量异常");
      for (size_t k = 0; k < stages.size(); ++k)
      {
        int64_t actual = 0;
        for (const auto &s : stages[k].solution.sub_trajectory)
        {
          const auto &jt = s.trajectory.joint_trajectory;
          const auto &points = jt.points;
          if (points.empty()) continue;
          actual += rclcpp::Duration(points.back().time_from_start).nanoseconds();
          const auto &scale = k == 0 ? settings.pregrasp : k == 1 ? settings.approach : settings.extract;
          const auto stage = k == 0 ? "pregrasp" : k == 1 ? "approach" : "extract";
          for (size_t j = 0; j < jt.joint_names.size(); ++j)
          {
            const auto &name = jt.joint_names[j];
            if (name == "gripper_state_joint") continue;
            const auto &bounds = robot.resources->model->getVariableBounds(name);
            const double v = bounds.max_velocity_, a = bounds.max_acceleration_;
            const auto key = "robot_description_planning.joint_limits." + name;
            if (!bounds.velocity_bounded_ || !bounds.acceleration_bounded_ ||
                std::abs(v - param(key + ".max_velocity").as_double()) > 1e-9 ||
                std::abs(a - param(key + ".max_acceleration").as_double()) > 1e-9)
              throw std::runtime_error("规划模型未采用设置的关节上限 " + name);
            double pv = 0., pa = 0., travel = 0.;
            for (size_t n = 0; n < points.size(); ++n)
            {
              const auto &point = points[n];
              const double vj = point.velocities.at(j), aj = point.accelerations.at(j);
              if (!std::isfinite(vj) || !std::isfinite(aj))
                throw std::runtime_error("轨迹速度或加速度无效");
              pv = std::max(pv, std::abs(vj));
              pa = std::max(pa, std::abs(aj));
              if (n) travel += std::abs(point.positions.at(j) - points[n-1].positions.at(j));
            }
            peaks << trial << ',' << i+1 << ',' << order[i] << ',' << stage << ',' << name << ','
                  << v << ',' << a << ',' << scale.velocity << ',' << scale.acceleration << ','
                  << v*scale.velocity << ',' << a*scale.acceleration << ','
                  << pv << ',' << pa << ',' << travel << '\n';
          }
        }
        const auto t = pick::executionTimes(durations.at(final.selected_id),
                                            settings.parallel_open, settings.close_ns);
        if (actual != (k == 0 ? t[0]+t[1] : k == 1 ? t[2]+t[3] : t[4]))
          throw std::runtime_error("候选时间与执行阶段不一致");
      }
      std::ofstream out(prefix + ".ns");
      out.exceptions(std::ios::badbit | std::ios::failbit);
      for (const auto &[n, t] : durations)
        out << n << ' ' << t[0] << ' ' << t[1] << ' ' << t[2] << ' ' << t[3] << ' ' << t[4] << '\n';
    }
  }
  return 0;
}
} // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int status = 1;
  try
  {
    status = run(std::make_shared<rclcpp::Node>("pick_benchmark",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)));
  }
  catch (const std::exception &e)
  {
    std::cerr << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return status;
}
