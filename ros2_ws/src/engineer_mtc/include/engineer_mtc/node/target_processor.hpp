#pragma once
#include <engineer_msg/msg/mineral_layout.hpp>
#include "engineer_mtc/node/mtc_runtime.hpp"
#include "engineer_mtc/shared/vision_target_buffer.hpp"
#include <engineer_msg/msg/vision_health.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

namespace engineer_mtc
{
class MtcFeedback;
class TaskExecutor;

/// 目标缓存的配置输入，由使用它的业务 planner 读取。
struct TargetSettings
{
  std::string pose_topic;
  int index;
  int average_samples;
  double max_age;
  double average_max_age;
  std::string detection_topic;
  double detection_max_age{2.0};
};

enum class TargetSource
{
  Pick,
  Exchange
};

/// 目标输入、时效检查、坐标转换和空闲场景预览
class TargetProcessor
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::TaskStatus;
  using Execute = moveit_task_constructor_msgs::action::ExecuteTaskSolution;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Execute>;

  TargetProcessor(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback,
                  TaskExecutor &executor, const TargetSettings &pick,
                  const TargetSettings &exchange)
      : node_(node), runtime_(runtime), feedback_(feedback),
        executor_(executor), pick_{pick, {}, {}}, exchange_{exchange, {}, {}}
  {
  }

  bool ready(uint8_t mode);
  using Layout = engineer_msg::msg::MineralLayout;
  Layout::ConstSharedPtr prepare(uint8_t mode, bool batch = false);
  void subscribeLayout();
  void subscribePickDetections();
  void release();
  void updateVision(MtcRuntime::Frame::ConstSharedPtr message,
                    TargetSource source = TargetSource::Pick);
  void updateManual(geometry_msgs::msg::PoseStamped::ConstSharedPtr message);
  /// 视觉样本各自按采集时间转到基座后求均值；手动目标保持单帧。
  geometry_msgs::msg::PoseStamped selectTarget(bool manual);
  geometry_msgs::msg::PoseStamped selectExchangeTarget();
  void clearPickPreview();
  Eigen::Isometry3d targetInBase(const geometry_msgs::msg::PoseStamped &target);
  void checkFreshJoints();
  void previewTarget();

private:
  struct Input
  {
    TargetSettings settings;
    VisionTargetBuffer history;
    geometry_msgs::msg::PoseArray::ConstSharedPtr latest;
    std::chrono::steady_clock::time_point received{};
    uint64_t token = 0;
    bool ready = false;
  };
  geometry_msgs::msg::PoseStamped select(Input &input, bool manual);
  void clearPickPreviewLocked();
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  TaskExecutor &executor_;
  Input pick_, exchange_;
  Layout::ConstSharedPtr layout_;
  rclcpp::Subscription<Layout>::SharedPtr layout_sub_;
  rclcpp::Subscription<engineer_msg::msg::VisionHealth>::SharedPtr health_sub_;
  std::chrono::steady_clock::time_point health_until_{};
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub_;
  vision_msgs::msg::Detection2DArray::ConstSharedPtr detections_;
  std::chrono::steady_clock::time_point detections_received_{};
  std::optional<geometry_msgs::msg::PoseStamped> snapshot_;
  std::optional<TargetSource> preview_source_;
};
} // namespace engineer_mtc
