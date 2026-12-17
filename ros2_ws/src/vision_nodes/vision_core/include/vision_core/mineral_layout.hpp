#pragma once
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace vision_core
{
using Vec = Eigen::Vector3d;
struct MineralObservation
{
  Vec position, axis; // energy_link in base_link. ICP may reverse the axis.
};

struct MineralLayout
{
  // X points to slot 0, Y to the clockwise tangent, Z away from the camera.
  Eigen::Isometry3d station = Eigen::Isometry3d::Identity();
  double radius = 0, error = 0, max_axis_deg = 0;
  std::array<bool, 6> observed{};
  std::array<int, 6> indices{-1,-1,-1,-1,-1,-1};
  std::array<unsigned, 6> counts{};
  // Accepted ICP positions, indexed by the final spatial slot. Missing slots use the model.
  std::array<std::optional<Vec>, 6> observed_positions{};
  // Measured Z axes, with only their signs aligned to the layout's inward direction.
  std::array<std::optional<Vec>, 6> observed_axes{};
  Eigen::Isometry3d modelPose(int index) const;
  Eigen::Isometry3d pose(int index, double weight = 1.) const;
};

struct Projection
{
  Eigen::Isometry3d camera_from_base;
  double fx, fy;
};

struct LayoutDiagnostics
{
  const char* reason = "geometry";
  double max_axis_deg = 0;
};
struct LayoutSettings
{
  int minimum = 3;
  double radius = 0, residual = .015, axis_deg = 25, stability = .01;
};

Vec radial(int index);
std::optional<MineralLayout> estimateLayout(const std::vector<MineralObservation>& observations,
                                            const Projection& view, const LayoutSettings& settings, LayoutDiagnostics* report = nullptr);

// A window contains only distinct point cloud timestamps from one acquisition.
class LayoutWindow
{
public:
  void reset()
  {
    frames_.clear();
    view_.reset();
    stamp_ = 0;
  }
  const MineralLayout& last() const { return frames_.back(); }
  size_t size() const { return frames_.size(); }
  std::optional<MineralLayout> push(const std::vector<MineralObservation>& observations,
                                    const Projection& view, const LayoutSettings& settings,
                                    int64_t stamp, size_t required, LayoutDiagnostics* report = nullptr);

private:
  std::optional<Projection> view_;
  std::vector<MineralLayout> frames_;
  int64_t stamp_ = 0;
};
} // namespace vision_core
