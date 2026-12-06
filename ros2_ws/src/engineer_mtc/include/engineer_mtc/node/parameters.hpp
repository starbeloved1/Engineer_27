#pragma once
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include <cmath>
#include <limits>
#include <rclcpp/rclcpp.hpp>

namespace engineer_mtc::parameters
{
template <class T> T read(rclcpp::Node &node, const std::string &name, const T &fallback)
{
  return node.has_parameter(name) ? node.get_parameter(name).get_value<T>()
                                  : node.declare_parameter<T>(name, fallback);
}

inline double positive(rclcpp::Node &node, const std::string &name, double fallback,
                       double maximum = std::numeric_limits<double>::infinity())
{
  const double value = read(node, name, fallback);
  if (!std::isfinite(value) || value <= 0 || value > maximum)
    throw std::invalid_argument(name + " 须为范围内的有限正数");
  return value;
}

inline unsigned int count(rclcpp::Node &node, const std::string &name, int fallback)
{
  const int value = read(node, name, fallback);
  if (value < 1 || value > 64)
    throw std::invalid_argument(name + " 须在 1 到 64 之间");
  return static_cast<unsigned int>(value);
}

inline Eigen::Vector3d axis(rclcpp::Node &node, const std::string &name,
                            const std::vector<double> &fallback)
{
  const auto values = read(node, name, fallback);
  if (values.size() != 3)
    throw std::invalid_argument(name + " 须有三个分量");
  Eigen::Vector3d result(values[0], values[1], values[2]);
  if (!result.allFinite() || result.norm() < 1e-9)
    throw std::invalid_argument(name + " 须为有限非零向量");
  return result.normalized();
}

inline MotionSettings motion(rclcpp::Node &node, const std::string &prefix,
                             const RobotSettings &robot)
{
  MotionSettings result;
  result.robot = robot;
  result.pipeline = read(node, prefix + ".planning_pipeline", std::string("ompl"));
  result.planner_id = read(node, prefix + ".planner_id", std::string("RRTConnectkConfigDefault"));
  result.planning_time = positive(node, prefix + ".planning_time", 5., 30.);
  result.velocity_scale = positive(node, prefix + ".velocity_scaling", .2, 1.);
  result.acceleration_scale = positive(node, prefix + ".acceleration_scaling", .2, 1.);
  result.cartesian_step = positive(node, prefix + ".cartesian_step", .005);
  result.planning_attempts = count(node, prefix + ".planning_attempts", 10);
  return result;
}

} // namespace engineer_mtc::parameters
