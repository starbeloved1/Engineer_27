#pragma once
#include "engineer_mtc/shared/grasp_geometry.hpp"
#include "engineer_mtc/shared/motion_settings.hpp"
#include <moveit/collision_detection/collision_matrix.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>
#include <functional>

// 封装常用的MTC命令
namespace engineer_mtc
{
namespace mtc = moveit::task_constructor;
using CollisionMatrix = collision_detection::AllowedCollisionMatrix;

/// 保存指定物体与其他物体的原碰撞许可，以便临时放行后逐对恢复。
class ContactPairs
{
public:
  /// 创建空接触对集合。
  ContactPairs() = default;
  /// 从 baseline 记录 object 与 others 之间的碰撞许可。
  ContactPairs(const CollisionMatrix &baseline, std::string object,
               std::vector<std::string> others);
  /// 在给定矩阵中放行本集合的接触对。
  void allow(CollisionMatrix &matrix) const;
  /// 在给定矩阵中恢复本集合记录的原许可。
  void restore(CollisionMatrix &matrix) const;

private:
  struct Entry
  {
    std::string other;
    bool present;
    collision_detection::AllowedCollision::Type type;
    collision_detection::DecideContactFn predicate;
  };
  std::string object_;
  std::vector<Entry> entries_;
};

/// 无运动的 ACM 更新节点；反向传播时使用显式逆操作，支持 Connect 两侧的规划。
/// 仅更新许可，不额外检查恢复后的端点，沿用原阶段结束时的恢复语义。
using CollisionUpdate =
    std::function<void(CollisionMatrix &, const planning_scene::PlanningScene &)>;
std::unique_ptr<mtc::Stage> collisionUpdate(const std::string &name, CollisionUpdate forward,
                                            CollisionUpdate backward);

struct MotionStages
{
  /// 根据节点和配置创建 OMPL、笛卡尔和关节插值规划器
  enum class Use { All, Pregrasp, Tail };
  MotionStages(const rclcpp::Node::SharedPtr &node, const MotionSettings &settings, Use use = Use::All);
  const MotionSettings &settings;
  mtc::solvers::PipelinePlannerPtr pipeline;
  mtc::solvers::CartesianPathPtr cartesian;
  mtc::solvers::JointInterpolationPlannerPtr joints;
};

/// 创建已加载机器人模型与组配置的 Task，model 为空时复用节点资源
std::unique_ptr<mtc::Task> makeTask(const rclcpp::Node::SharedPtr &node,
                                    const MotionSettings &settings, const std::string &name,
                                    const moveit::core::RobotModelConstPtr &model = {});
/// 创建读取当前机器人状态并检查关节范围的阶段
std::unique_ptr<mtc::stages::PredicateFilter> currentState();
/// 创建夹爪运动阶段，close 为 true 时闭合，为 false 时打开
std::unique_ptr<mtc::stages::MoveTo> gripperMove(const MotionStages &motion, bool close);
/// 创建名为 name 的机械臂连接阶段，使用 OMPL 规划器
std::unique_ptr<mtc::stages::Connect> armConnect(const MotionStages &motion,
                                                 const std::string &name);
/// 创建沿基座下 direction 移动 distance 米的直线阶段
std::unique_ptr<mtc::stages::MoveRelative> relativeMove(const MotionStages &motion,
                                                        const std::string &name,
                                                        const Eigen::Vector3d &direction,
                                                        double distance, bool backward = false);
/// 基于 monitor 的场景生成 IK 候选，上限由调用者明确传入
std::unique_ptr<mtc::stages::ComputeIK> contactIK(const MotionStages &motion, mtc::Stage &monitor,
                                                  const std::string &name,
                                                  const Eigen::Isometry3d &goal,
                                                  unsigned int max_ik_solutions);

std::string storedObjectId(const std::string &active_id);
} // namespace engineer_mtc
