#pragma once
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/planning_scene/planning_scene.h>
#include <map>

namespace engineer_mtc
{
// Shared immutable robot model; the queue serializes all planner use.
struct PlanningResources
{
  using Pipeline = moveit::task_constructor::solvers::PipelinePlanner;
  robot_model_loader::RobotModelLoader loader;
  moveit::core::RobotModelConstPtr model;
  std::map<std::string, planning_pipeline::PlanningPipelinePtr> pipelines;
  planning_scene::PlanningSceneConstPtr empty_scene;
  double init_seconds{};

  explicit PlanningResources(const rclcpp::Node::SharedPtr &node)
      : loader(node), model(loader.getModel())
  {
    if (!model)
      throw std::runtime_error("无法加载机器人模型");
    // Build collision geometry once. Every solve clones it and applies a full snapshot.
    empty_scene = std::make_shared<planning_scene::PlanningScene>(model);
    for (const auto prefix : {"pick", "place", "exchange"})
    {
      const auto name = node->get_parameter(std::string(prefix) + ".planning_pipeline").as_string();
      if (pipelines.count(name))
        continue;
      Pipeline::Specification spec;
      spec.model = model;
      spec.ns = spec.pipeline = name;
      auto pipeline = Pipeline::create(node, spec);
      if (!pipeline)
        throw std::runtime_error("无法初始化规划管线 " + name);
      pipelines.emplace(name, std::move(pipeline));
    }
  }
};
} // namespace engineer_mtc
