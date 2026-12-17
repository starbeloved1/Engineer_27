#include "engineer_mtc/shared/energy_scene.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"
#include <algorithm>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <urdf/model.h>

// 矿
namespace engineer_mtc
{

// 读取urdf
EnergyScene::EnergyScene(const std::string &path, const std::string &id, const std::string &frame)
    : service_node_(std::make_shared<rclcpp::Node>("engineer_mtc_scene_client",
                                                   rclcpp::NodeOptions()
                                                       .use_global_arguments(false)
                                                       .start_parameter_services(false)
                                                       .start_parameter_event_publisher(false))),
      scene_client_(
          service_node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene"))
{
  model_ = loadModel(path, id, frame);
}

moveit_msgs::msg::CollisionObject EnergyScene::loadModel(const std::string &path,
                                                         const std::string &id,
                                                         const std::string &frame)
{
  moveit_msgs::msg::CollisionObject object;
  urdf::Model model;
  if (!model.initFile(path))
    throw std::runtime_error("无法读取矿 URDF: " + path);
  object.id = id;
  object.header.frame_id = frame;
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  object.pose.orientation.w = 1;
  for (const auto &collision : model.getRoot()->collision_array)
  {
    shape_msgs::msg::SolidPrimitive primitive;
    if (const auto box = std::dynamic_pointer_cast<urdf::Box>(collision->geometry))
    {
      primitive.type = primitive.BOX;
      primitive.dimensions = {box->dim.x, box->dim.y, box->dim.z};
    }
    else if (const auto cylinder = std::dynamic_pointer_cast<urdf::Cylinder>(collision->geometry))
    {
      primitive.type = primitive.CYLINDER;
      primitive.dimensions = {cylinder->length, cylinder->radius};
    }
    else
      throw std::runtime_error("矿碰撞模型只支持 box/cylinder");
    geometry_msgs::msg::Pose pose;
    const auto &o = collision->origin;
    pose.position.x = o.position.x;
    pose.position.y = o.position.y;
    pose.position.z = o.position.z;
    pose.orientation.x = o.rotation.x;
    pose.orientation.y = o.rotation.y;
    pose.orientation.z = o.rotation.z;
    pose.orientation.w = o.rotation.w;
    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(pose);
  }
  if (object.primitives.size() != 3)
    throw std::runtime_error("矿应有三个碰撞几何体");
  return object;
}

// 在planningscene的指定位置加入矿
bool EnergyScene::put(const Eigen::Isometry3d &pose)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scene_.getAttachedObjects({model_.id}).empty())
    return false;
  return scene_.applyCollisionObject(objectAt(pose));
}

moveit_msgs::msg::CollisionObject EnergyScene::objectAt(const Eigen::Isometry3d &pose) const
{
  auto object = model_;
  object.pose = transformPose(pose);
  return object;
}

moveit_msgs::msg::PlanningScene EnergyScene::snapshot()
{
  std::lock_guard<std::mutex> lock(mutex_);
  constexpr auto timeout = std::chrono::seconds(2);
  if (!scene_client_->wait_for_service(timeout))
    throw std::runtime_error("规划场景服务不可用");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  // A zero component mask requests the complete scene.
  auto future = scene_client_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(service_node_, future, timeout) !=
      rclcpp::FutureReturnCode::SUCCESS)
  {
    scene_client_->remove_pending_request(future);
    throw std::runtime_error("读取规划场景超时");
  }
  auto scene = future.get()->scene;
  if (scene.is_diff || scene.robot_state.joint_state.name.empty())
    throw std::runtime_error("未获得完整场景快照");
  auto &world = scene.world.collision_objects;
  world.erase(std::remove_if(world.begin(), world.end(), [&](const auto &obj) {
    return obj.id == model_.id;
  }), world.end());
  for (const auto &obj : scene.robot_state.attached_collision_objects)
    if (obj.object.id == model_.id) throw std::runtime_error("活动矿仍然附着");
  return scene;
}

// 删除矿
void EnergyScene::remove()
{
  std::lock_guard<std::mutex> lock(mutex_);
  scene_.removeCollisionObjects({model_.id});
}

bool EnergyScene::removePreview()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scene_.getAttachedObjects({model_.id}).empty())
    return false;
  moveit_msgs::msg::CollisionObject object;
  object.id = model_.id;
  object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  return scene_.applyCollisionObject(object);
}

void EnergyScene::clearActive()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto read_scene = [&]() {
    constexpr auto timeout = std::chrono::seconds(2);
    if (!scene_client_->wait_for_service(timeout))
      throw std::runtime_error("清理活动矿时规划场景服务不可用");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components =
        moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS |
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES;
    auto future = scene_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(service_node_, future, timeout) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
      scene_client_->remove_pending_request(future);
      throw std::runtime_error("清理活动矿时读取规划场景超时");
    }
    return future.get()->scene;
  };
  auto current = read_scene();
  moveit_msgs::msg::PlanningScene diff;
  diff.is_diff = true;
  diff.robot_state.is_diff = true;
  for (const auto &attached : current.robot_state.attached_collision_objects)
  {
    if (attached.object.id != model_.id)
      continue;
    moveit_msgs::msg::AttachedCollisionObject removal;
    removal.link_name = attached.link_name;
    removal.object.id = model_.id;
    removal.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    diff.robot_state.attached_collision_objects.push_back(std::move(removal));
  }
  if (!diff.robot_state.attached_collision_objects.empty())
  {
    if (!scene_.applyPlanningScene(diff))
      throw std::runtime_error("新一轮取矿未能解除活动矿附着");
    // Detaching can return the object to the world; query again before removing it.
    current = read_scene();
  }
  const auto is_active = [&](const auto &object) { return object.id == model_.id; };
  if (std::any_of(current.world.collision_objects.begin(),
                  current.world.collision_objects.end(), is_active))
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = model_.id;
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (!scene_.applyCollisionObject(object))
      throw std::runtime_error("新一轮取矿未能删除活动矿世界模型");
    current = read_scene();
  }
  if (std::any_of(current.robot_state.attached_collision_objects.begin(),
                  current.robot_state.attached_collision_objects.end(),
                  [&](const auto &attached) { return is_active(attached.object); }) ||
      std::any_of(current.world.collision_objects.begin(),
                  current.world.collision_objects.end(), is_active))
    throw std::runtime_error("新一轮取矿未能清除活动矿场景");
}

// 查询矿和机械臂的附着情况
void EnergyScene::releaseStored(const std::string &tip)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto &id = model_.id;
  auto objects = scene_.getAttachedObjects({id});
  if (!objects.count(id) || objects.at(id).link_name != tip)
    throw std::runtime_error("存矿完成时末端附着对象不匹配");
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = tip;
  attached.object.id = id;
  attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  if (!scene_.applyAttachedCollisionObject(attached) ||
      !scene_.applyCollisionObject(attached.object) ||
      !scene_.getAttachedObjects({id}).empty() || !scene_.getObjects({id}).empty())
    throw std::runtime_error("存矿后未能清除活动矿");
}

bool EnergyScene::attached()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !scene_.getAttachedObjects({model_.id}).empty();
}

bool EnergyScene::stored(const std::string &id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return scene_.getObjects({id}).count(id) != 0;
}

Eigen::Isometry3d EnergyScene::attachedPose(const std::string &tip)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto objects = scene_.getAttachedObjects({model_.id});
  const auto found = objects.find(model_.id);
  if (found == objects.end() || found->second.link_name != tip ||
      found->second.object.header.frame_id != tip)
    throw std::runtime_error("规划场景没有末端坐标系下的持矿位姿");
  return poseTransform(found->second.object.pose);
}

void EnergyScene::checkStorage(const std::string &stored_id,
                               const std::vector<std::string> &contact_objects)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto objects = scene_.getObjects();
  if (objects.count(stored_id))
    throw std::runtime_error("存矿位已占用：" + stored_id);
  for (const auto &id : contact_objects)
    if (id == model_.id || id == stored_id || !objects.count(id))
      throw std::runtime_error("无效的槽内接触物体：" + id);
}

moveit_msgs::msg::AllowedCollisionMatrix EnergyScene::readCollisionMatrix()
{
  constexpr auto timeout = std::chrono::seconds(2);
  if (!scene_client_->wait_for_service(timeout))
    throw std::runtime_error("规划场景不可用，无法读取碰撞矩阵");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components =
      moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  auto future = scene_client_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(service_node_, future, timeout) !=
      rclcpp::FutureReturnCode::SUCCESS)
  {
    scene_client_->remove_pending_request(future);
    throw std::runtime_error("读取碰撞矩阵超时");
  }
  return future.get()->scene.allowed_collision_matrix;
}

moveit_msgs::msg::AllowedCollisionMatrix EnergyScene::collisionMatrix()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return readCollisionMatrix();
}

void EnergyScene::setCollisionMatrix(const moveit_msgs::msg::AllowedCollisionMatrix &matrix)
{
  std::lock_guard<std::mutex> lock(mutex_);
  applyCollisionMatrix(matrix);
}

void EnergyScene::applyCollisionMatrix(const moveit_msgs::msg::AllowedCollisionMatrix &matrix)
{
  moveit_msgs::msg::PlanningScene diff;
  diff.allowed_collision_matrix = matrix;
  if (diff.allowed_collision_matrix.entry_names.empty())
  {
    CollisionMatrix explicit_matrix(matrix);
    for (size_t i = 0; i < matrix.default_entry_names.size(); ++i)
      explicit_matrix.setEntry(matrix.default_entry_names[i], matrix.default_entry_names[i],
                               matrix.default_entry_values.at(i));
    explicit_matrix.setEntry(model_.header.frame_id, model_.header.frame_id, false);
    explicit_matrix.getMessage(diff.allowed_collision_matrix);
  }
  diff.is_diff = true;
  diff.robot_state.is_diff = true;
  if (!scene_.applyPlanningScene(diff))
    throw std::runtime_error("无法更新规划场景碰撞矩阵");
}

} // namespace engineer_mtc
