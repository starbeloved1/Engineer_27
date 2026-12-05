#include "engineer_mtc/node/mtc_node.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/task_planner.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>

namespace engineer_mtc
{
namespace
{
template <class T> T parameter(rclcpp::Node &node, const std::string &name, const T &fallback)
{
  return node.has_parameter(name) ? node.get_parameter(name).get_value<T>()
                                  : node.declare_parameter<T>(name, fallback);
}
} // namespace

MtcNode::MtcNode(const rclcpp::NodeOptions &options) : Node("engineer_mtc", options)
{
  feedback_ = std::make_unique<MtcFeedback>(*this, runtime_);
  executor_ = std::make_unique<TaskExecutor>(*this, runtime_, *feedback_);
  target_ = std::make_unique<TargetProcessor>(*this, runtime_, *feedback_, *executor_);
  planner_ = std::make_unique<TaskPlanner>(*this, runtime_, *feedback_, *target_);

  auto text = [this](const char *key, const char *value)
  {
    return parameter(*this, key, std::string(value));
  };
  runtime_.settings_.group = text("planning_group", "arm_control");
  runtime_.settings_.tip = text("tip_link", "link_6");
  runtime_.settings_.base_frame = text("base_frame", "base_link");
  runtime_.settings_.pipeline = text("planning_pipeline", "ompl");
  runtime_.settings_.planner_id = text("planner_id", "RRTConnectkConfigDefault");
  runtime_.settings_.planning_time = parameter(*this, "planning_time", 5.0);
  runtime_.settings_.velocity_scale = parameter(*this, "velocity_scaling", 0.2);
  runtime_.settings_.acceleration_scale = parameter(*this, "acceleration_scaling", 0.2);
  runtime_.settings_.cartesian_step = parameter(*this, "cartesian_step", 0.005);
  runtime_.settings_.distance = parameter(*this, "pregrasp_distance", 0.07);
  const auto maxIkSolutions = [this](const std::string &name, int default_value)
  {
    const int count = parameter(*this, name, default_value);
    if (count < 1 || count > 64)
      throw std::invalid_argument(name + " 须在 1 到 64 之间");
    return static_cast<unsigned int>(count);
  };
  runtime_.settings_.max_ik_solutions = maxIkSolutions("max_ik_solutions", 10);
  runtime_.settings_.pick_max_ik_solutions = maxIkSolutions("pick_max_ik_solutions", 20);
  runtime_.settings_.include_approach = parameter(*this, "include_approach", true);
  if (!runtime_.settings_.include_approach)
    throw std::invalid_argument("外部取矿要求 include_approach=true");
  runtime_.max_target_age_ = parameter(*this, "max_target_age", 1.5);
  runtime_.max_joint_age_ = parameter(*this, "max_joint_age", 1.0);
  runtime_.hardware_timeout_ = parameter(*this, "hardware_status_timeout", .1);
  runtime_.target_index_ = parameter(*this, "target_index", 0);
  runtime_.target_average_samples_ = parameter(*this, "target_average_samples", 5);
  runtime_.target_average_max_age_ = parameter(*this, "target_average_max_age", 5.0);
  if (runtime_.target_average_samples_ < 1 || runtime_.target_average_samples_ > 100)
    throw std::invalid_argument("target_average_samples 须为 1 到 100 的整数");
  runtime_.execution_mode_ = text("execution_mode", "auto");
  if (runtime_.execution_mode_ != "auto" && runtime_.execution_mode_ != "step")
    throw std::invalid_argument("execution_mode 须为 auto 或 step");
  const auto zero = std::vector<double>{0, 0, 0};
  runtime_.object_to_tcp_ = xyzRpyTransform(
      parameter(*this, "object_to_tcp_xyz",
                std::vector<double>{-.000734251986318, -.001468988580768, .004329394048142}),
      parameter(*this, "object_to_tcp_rpy",
                std::vector<double>{.002550760731211, -.000000107428275, -.000003732645167}));
  runtime_.settings_.tip_to_tcp = xyzRpyTransform(parameter(*this, "tip_to_tcp_xyz", zero),
                                                  parameter(*this, "tip_to_tcp_rpy", zero));
  parameter(*this, "storage_xyz", std::vector<double>{-.277770576390778, .230947485257963, .19});
  parameter(*this, "storage_rpy", std::vector<double>{3.141592653589793, 0., 2.09439510});
  auto axis = [this](const char *key, const std::vector<double> &fallback)
  {
    const auto v = parameter(*this, key, fallback);
    if (v.size() != 3)
      throw std::invalid_argument(std::string(key) + " 须有三个分量");
    Eigen::Vector3d a(v[0], v[1], v[2]);
    if (!a.allFinite() || a.norm() < 1e-9)
      throw std::invalid_argument(std::string(key) + " 须为有限非零向量");
    return a.normalized().eval();
  };
  runtime_.settings_.approach_axis = axis("approach_axis", {1, 0, 0});
  runtime_.settings_.extraction_axis =
      axis("extraction_axis", {.000000116949, .002550757964758, -.999996746811604});
  runtime_.settings_.storage_axis = axis("storage_insertion_axis", {0, 0, -1});
  runtime_.settings_.storage_contact_objects =
      parameter(*this, "storage_contact_objects", std::vector<std::string>{});
  runtime_.settings_.extraction_distance = parameter(*this, "extraction_distance", .10);
  runtime_.settings_.storage_distance = parameter(*this, "storage_distance", .10);
  runtime_.settings_.retreat_distance = parameter(*this, "retreat_distance", .07);
  runtime_.settings_.touch_links =
      parameter(*this, "touch_links", std::vector<std::string>{"link_6"});
  runtime_.settings_.gripper_group = text("gripper_group", "gripper");
  runtime_.settings_.object_id = text("object_id", "energy");
  for (double v : {runtime_.settings_.planning_time, runtime_.settings_.distance,
                   runtime_.settings_.cartesian_step, runtime_.max_target_age_,
                   runtime_.max_joint_age_, runtime_.target_average_max_age_,
                   runtime_.hardware_timeout_, runtime_.settings_.velocity_scale,
                   runtime_.settings_.acceleration_scale, runtime_.settings_.extraction_distance,
                   runtime_.settings_.storage_distance, runtime_.settings_.retreat_distance})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("时间、距离及缩放须为有限正数");
  if (runtime_.settings_.planning_time > 30 || runtime_.settings_.velocity_scale > 1 ||
      runtime_.settings_.acceleration_scale > 1 || runtime_.target_index_ < 0)
    throw std::invalid_argument("规划时间须不超过30s，缩放不超过1，下标非负");
  const auto share = ament_index_cpp::get_package_share_directory("moveit_config");
  runtime_.energy_ =
      std::make_unique<EnergyScene>(text("energy_urdf", (share + "/energy/energy.urdf").c_str()),
                                    runtime_.settings_.object_id, runtime_.settings_.base_frame);
  runtime_.tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  runtime_.tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*runtime_.tf_buffer_);
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  runtime_.status_pub_ = create_publisher<Status>("~/pick_status", qos);
  runtime_.stage_pub_ = create_publisher<std_msgs::msg::UInt8>("~/pick_stage", qos);
  runtime_.gripper_pub_ = create_publisher<std_msgs::msg::Bool>("/gripper_close", qos);
  runtime_.object_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("~/object_pose_base", qos);
  runtime_.grasp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/grasp_tcp", qos);
  runtime_.pregrasp_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("~/pregrasp_pose", qos);
  runtime_.display_pub_ =
      create_publisher<moveit_msgs::msg::DisplayTrajectory>("~/display_planned_path", qos);
  runtime_.preview_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("~/preview_markers", qos);
  feedback_->clearPreview();
  runtime_.vision_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      text("pose_topic", "/vision/icp/object_poses"), rclcpp::QoS(1).reliable(),
      [this](geometry_msgs::msg::PoseArray::ConstSharedPtr m)
      {
        target_->updateVision(m);
      });
  runtime_.manual_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/manual_object_pose", rclcpp::QoS(1).reliable(),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m)
      {
        target_->updateManual(m);
      });
  runtime_.joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&TaskExecutor::updateJoints, executor_.get(), std::placeholders::_1));
  runtime_.hardware_sub_ = create_subscription<engineer_msg::msg::HardwareStatus>(
      "/serial_driver/status", qos,
      std::bind(&TaskExecutor::updateHardware, executor_.get(), std::placeholders::_1));
  runtime_.service_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto service = [this](const std::string &name, auto callback)
  {
    return create_service<Trigger>(name, callback, rmw_qos_profile_services_default,
                                   runtime_.service_group_);
  };
  runtime_.plan_service_ =
      service("~/plan",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                planner_->plan(PlanRequest::Vision, *r);
              });
  runtime_.manual_service_ =
      service("~/plan_manual",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                planner_->plan(PlanRequest::Manual, *r);
              });
  runtime_.place_service_ =
      service("~/plan_place",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                planner_->plan(PlanRequest::Place, *r);
              });
  runtime_.execute_service_ =
      service("~/execute",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                executor_->startExecution(false, *r);
              });
  runtime_.next_service_ =
      service("~/next_stage",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                executor_->startExecution(true, *r);
              });
  runtime_.cancel_service_ =
      service("~/cancel",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                executor_->cancel(*r);
              });
  runtime_.replay_service_ =
      service("~/replay",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r)
              {
                planner_->replay(*r);
              });
  runtime_.execute_client_ = rclcpp_action::create_client<Execute>(this, "/execute_task_solution",
                                                                   runtime_.service_group_);
  runtime_.preview_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&TargetProcessor::previewTarget, target_.get()));
  runtime_.status_.execution_mode = runtime_.execution_mode_;
  feedback_->setStatus(Status::IDLE, 0, "等待有效目标；plan 只规划，execute 执行");
  RCLCPP_INFO(get_logger(),
              "MTC ready: mode=%s; plan / plan_place / execute / next_stage / cancel / replay",
              runtime_.execution_mode_.c_str());
}

MtcNode::~MtcNode()
{
  runtime_.cancel_requested_ = true;
  {
    std::lock_guard<std::mutex> l(runtime_.goal_mutex_);
    if (runtime_.active_goal_ && rclcpp::ok())
      runtime_.execute_client_->async_cancel_goal(runtime_.active_goal_);
  }
  if (runtime_.worker_.joinable())
    runtime_.worker_.join();
}

} // namespace engineer_mtc
