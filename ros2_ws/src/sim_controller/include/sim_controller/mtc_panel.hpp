#pragma once
#include <engineer_msg/msg/recovery_status.hpp>
#include <engineer_msg/msg/pick_queue_status.hpp>
class QComboBox;
class QCheckBox;
#include <engineer_msg/msg/icp_diagnostics.hpp>
#include <engineer_msg/msg/recorder_status.hpp>
#include <engineer_msg/msg/execution_diagnostics.hpp>
#include <engineer_msg/msg/pick_diagnostics.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <engineer_msg/msg/task_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>

class QLabel;
class QTabWidget;
class QTextBrowser;
class QPushButton;
class QTimer;

namespace sim_controller
{
/// 通过现有 MTC 服务控制规划和执行，并显示任务反馈
class MtcPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MtcPanel(QWidget *parent = nullptr);
  ~MtcPanel() override;
  void onInitialize() override;

private:
  using Trigger = std_srvs::srv::Trigger;
  using Status = engineer_msg::msg::TaskStatus;
  enum CommandIndex
  {
    Plan,
    PlanManual,
    PlanPlace,
    Execute,
    Next,
    Cancel,
    Replay,
    Start,
    Recover,
    CommandCount
  };
  struct Command
  {
    QPushButton *button = nullptr;
    rclcpp::Client<Trigger>::SharedPtr client;
    bool pending = false;
    int64_t request_id = 0;
    std::chrono::steady_clock::time_point started;
  };

  /// 异步发送指定服务请求，结果显示在面板中
  void request(size_t index);
  /// 根据任务状态、服务连接和待返回请求更新按钮
  void updateControls();
  /// 显示节点发布的任务状态和阶段信息
  void updateStatus(const Status &status);

  std::array<Command, CommandCount> commands_;
  Status status_;
  bool status_received_ = false;
  using Health = engineer_msg::msg::RecoveryStatus;
  rclcpp::Subscription<Health>::SharedPtr health_subscription_;
  Health health_;
  std::chrono::steady_clock::time_point last_health_{};
  QLabel *health_label_;
  QLabel *status_label_;
  QLabel *detail_label_;
  QLabel *response_label_;
  QTabWidget *tabs_;
  QTextBrowser *planning_;
  QTextBrowser *vision_;
  using Icp = engineer_msg::msg::IcpDiagnostics;
  rclcpp::Subscription<Icp>::SharedPtr icp_subscription_;
  Icp::ConstSharedPtr icp_;
  Icp::ConstSharedPtr last_failure_;
  void showVision();
  using Diagnostics = engineer_msg::msg::PickDiagnostics;
  rclcpp::Subscription<Diagnostics>::SharedPtr diagnostics_subscription_;
  using Queue = engineer_msg::msg::PickQueueStatus;
  rclcpp::Subscription<Queue>::SharedPtr queue_subscription_;
  Queue::ConstSharedPtr queue_;
  std::array<Diagnostics::ConstSharedPtr, 4> reports_;
  using Recording = engineer_msg::msg::RecorderStatus;
  using Execution = engineer_msg::msg::ExecutionDiagnostics;
  rclcpp::Subscription<Recording>::SharedPtr recording_sub_;
  rclcpp::Subscription<Execution>::SharedPtr execution_sub_;
  std::chrono::steady_clock::time_point heartbeat_ = std::chrono::steady_clock::now();
  QLabel *recording_;
  QLabel *execution_;
  QLabel *progress_;
  QComboBox *selection_;
  QCheckBox *details_;
  void showQueue();
  void showDiagnostics();
  QTimer *timer_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<Status>::SharedPtr status_subscription_;
};
} // namespace sim_controller
