#include "engineer_mtc/node/mtc_node.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/task_executor.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/node/task_planner.hpp"
#include "engineer_mtc/node/parameters.hpp"
#include "engineer_mtc/pick/planner.hpp"
#include "engineer_mtc/place/planner.hpp"
#include "engineer_mtc/exchange/planner.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>

namespace engineer_mtc
{
MtcNode::MtcNode(const rclcpp::NodeOptions &options) : Node("engineer_mtc", options)
{
  using parameters::read;
  auto text = [this](const char *key, const char *fallback)
  {
    return read(*this, key, std::string(fallback));
  };
  runtime_.robot_.group = text("robot.planning_group", "arm_control");
  runtime_.robot_.tip = text("robot.tip_link", "link_6");
  runtime_.robot_.base_frame = text("robot.base_frame", "base_link");
  runtime_.robot_.gripper_group = text("robot.gripper_group", "gripper");
  runtime_.robot_.velocity_scale = parameters::positive(*this, "robot.velocity_scaling", .2, 1.);
  runtime_.robot_.acceleration_scale = parameters::positive(*this, "robot.acceleration_scaling", .2, 1.);
  const auto zero = std::vector<double>{0, 0, 0};
  runtime_.robot_.tip_to_tcp = xyzRpyTransform(read(*this, "robot.tip_to_tcp_xyz", zero),
                                               read(*this, "robot.tip_to_tcp_rpy", zero));
  runtime_.max_joint_age_ = parameters::positive(*this, "execution.max_joint_age", 1.0);
  runtime_.hardware_timeout_ = parameters::positive(*this, "execution.hardware_status_timeout", .1);
  runtime_.execution_mode_ = text("execution.mode", "auto");
  if (runtime_.execution_mode_ != "auto" && runtime_.execution_mode_ != "step")
    throw std::invalid_argument("execution.mode 须为 auto 或 step");

  // 参数归各业务 planner 声明与校验，节点仅负责初始化输入和共享资源。
  const auto object_id = text("scene.object_id", "energy");
  pick::readSettings(*this, runtime_.robot_, object_id);
  place::readSettings(*this, runtime_.robot_, object_id);
  exchange::readSettings(*this, runtime_.robot_);
  const auto target_settings = pick::readTargetSettings(*this);
  const auto exchange_target_settings = exchange::readTargetSettings(*this);
  if (get_node_topics_interface()->resolve_topic_name(target_settings.pose_topic) ==
      get_node_topics_interface()->resolve_topic_name(exchange_target_settings.pose_topic))
    throw std::invalid_argument("取矿与兑矿必须使用独立视觉输入话题");
  const auto share = ament_index_cpp::get_package_share_directory("moveit_config");
  const auto energy_urdf = text("scene.energy_urdf", "");
  runtime_.energy_ = std::make_unique<EnergyScene>(
      energy_urdf.empty() ? share + "/energy/energy.urdf" : energy_urdf, object_id,
      runtime_.robot_.base_frame);
  feedback_ = std::make_unique<MtcFeedback>(*this, runtime_);
  executor_ = std::make_unique<TaskExecutor>(*this, runtime_, *feedback_);
  target_ = std::make_unique<TargetProcessor>(*this, runtime_, *feedback_, *executor_,
                                              target_settings, exchange_target_settings);
  planner_ = std::make_unique<TaskPlanner>(*this, runtime_, *feedback_, *target_);
  runtime_.tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  runtime_.tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*runtime_.tf_buffer_);
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  runtime_.status_pub_ = create_publisher<Status>("~/task_status", qos);
  runtime_.stage_pub_ = create_publisher<std_msgs::msg::UInt8>("~/task_stage", qos);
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
      target_settings.pose_topic, rclcpp::QoS(1).reliable(),
      [this](geometry_msgs::msg::PoseArray::ConstSharedPtr m)
      {
        target_->updateVision(m);
      });
  runtime_.exchange_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      exchange_target_settings.pose_topic, rclcpp::QoS(1).reliable(),
      [this](geometry_msgs::msg::PoseArray::ConstSharedPtr message)
      {
        target_->updateVision(message, TargetSource::Exchange);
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
  runtime_.exchange_service_ =
      service("~/plan_exchange",
              [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
              {
                planner_->plan(PlanRequest::Exchange, *response);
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
              "MTC ready: mode=%s; plan / plan_place / plan_exchange / execute / next_stage / "
              "cancel / replay",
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
