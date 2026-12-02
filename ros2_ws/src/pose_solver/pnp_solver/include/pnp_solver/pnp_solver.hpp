#pragma once

#include "pnp_solver/types.hpp"

namespace pnp_solver
{
ObjectPoints loadObjectPoints(const std::string& path);

class PnpSolver
{
public:
  PnpSolver(ObjectPoints points_mm, SolverSettings settings);
  PoseEstimate solve(const TargetGroup& group, const cv::Matx33d& camera_matrix,
                     const cv::Mat& distortion) const;

private:
  ObjectPoints points_mm_;
  SolverSettings settings_;
};
}  // namespace pnp_solver
