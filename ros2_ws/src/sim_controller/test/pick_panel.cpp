#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include "sim_controller/mtc_panel.hpp"
#include <QApplication>
#include <QTextBrowser>
#include <QTabWidget>
#include <QPushButton>
#include <thread>

int main(int argc, char **argv)
{
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("test_panel");
  using Status = engineer_msg::msg::TaskStatus;
  using Diagnostics = engineer_msg::msg::PickDiagnostics;
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  auto status = node->create_publisher<Status>("/engineer_mtc/task_status", qos);
  using Icp = engineer_msg::msg::IcpDiagnostics;
  auto vision = node->create_publisher<Icp>("/vision/icp/object_poses/diagnostics", qos);
  auto diag = node->create_publisher<Diagnostics>("/engineer_mtc/pick_diagnostics", qos);
  sim_controller::MtcPanel panel;
  panel.onInitialize();
  using Queue = engineer_msg::msg::PickQueueStatus;
  auto queue = node->create_publisher<Queue>("/engineer_mtc/pick_queue_status", qos);
  Status s;
  s.task_id = 42;
  s.vision_token = 777;
  s.task_type = Status::TASK_PICK;
  s.multi_target = true;
  s.pick_index = 1;
  s.target_id = 1;
  s.phase = Status::READY;
  Diagnostics d;
  d.task_id = s.task_id;
  d.vision_token = s.vision_token;
  d.final_report = true;
  d.pick_index = 1;
  d.target_id = 1;
  d.angle_deg = -20;
  d.selected_id = 3;
  d.candidates = 4;
  d.examples = {"跳变 <10>"};
  d.joint_names = {"wrist"};
  d.joint_travel_rad = {M_PI};
  d.tcp_distance = .1;
  d.detour_ratio = 1.25;
  auto *v = panel.findChild<QTextBrowser *>("视觉诊断");
  auto *p = panel.findChild<QTextBrowser *>("规划诊断");
  auto *tabs = panel.findChild<QTabWidget *>();
  if (!v || !p || !tabs || panel.findChildren<QPushButton *>().size() != 9) return 1;
  auto wait = [&](auto predicate)
  {
    for (int i = 0; i < 160; ++i)
    {
      app.processEvents();
      if (predicate()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  };
  using Health = engineer_msg::msg::RecoveryStatus;
  auto health = node->create_publisher<Health>("/engineer_mtc/recovery_status", 1);
  Health h;
  h.state = Health::VERIFY_STOP;
  h.message = "MTC 锁定";
  if (!wait([&] {
    health->publish(h);
    for (auto *label : panel.findChildren<QLabel *>())
      if (label->text() == "MTC 锁定") return true;
    return false;
  })) return 10;
  if (!wait([&] {
    for (auto *label : panel.findChildren<QLabel *>())
      if (label->text().contains("心跳中断")) return true;
    return false;
  })) return 11;
  Icp frame;
  frame.token = s.vision_token;
  frame.reason = "too_few_observations";
  frame.samples_required = 5;
  frame.rois.resize(1);
  frame.rois[0].reason = "points";
  vision->publish(frame);
  status->publish(s);
  if (!wait([&]{ return v->toPlainText().contains("点数不足") && tabs->currentIndex() == 0; })) return 2;
  frame.samples = 5;
  frame.reason = "ok";
  frame.rois[0].accepted = true;
  frame.rois[0].reason = "ok";
  frame.layout_fitted = true;
  frame.radius = .11;
  vision->publish(frame);
  diag->publish(d);
  if (!wait([&]{ return p->toPlainText().contains("选中") && !p->toPlainText().contains("wrist"); })) return 6;
  panel.findChild<QCheckBox *>()->setChecked(true);
  if (!wait([&]{
    const auto text = p->toPlainText();
    return text.contains("#3 (-20°)") && text.contains("wrist · 180.0°") &&
           text.contains("跳变 <10>") && text.contains("绕行 1.25") && tabs->currentIndex() == 1 &&
           v->toPlainText().contains("110.0 mm") && v->toPlainText().contains("上次异常");
  })) return 3;
  Queue q;
  q.vision_token = s.vision_token;
  q.task_id = s.task_id;
  q.plans.resize(3);
  auto &second = q.plans[1];
  second.pick_index = 2;
  second.target_id = 2;
  second.state = second.READY;
  second.planning_source = Diagnostics::BACKGROUND;
  second.plan_attempt = 1;
  queue->publish(q);
  auto *combo = panel.findChild<QComboBox *>();
  auto *progress = panel.findChild<QLabel *>("pickQueue");
  if (!wait([&] { return progress->text().contains("后台 已就绪"); })) return 7;
  tabs->setCurrentIndex(0);
  d.pick_index = d.target_id = 2;
  d.plan_attempt = 1;
  d.planning_source = Diagnostics::BACKGROUND;
  diag->publish(d);
  combo->setCurrentIndex(2);
  if (!wait([&] { return p->toPlainText().contains("矿位 2") && tabs->currentIndex() == 0; })) return 8;
  combo->setCurrentIndex(0);
  if (!p->toPlainText().contains("矿位 1")) return 9;
  ++second.plan_attempt;
  queue->publish(q);
  ++s.pick_index;
  status->publish(s);
  if (!wait([&]{ return p->toPlainText().isEmpty() && !v->toPlainText().isEmpty(); })) return 4;
  ++s.task_id;
  ++s.vision_token;
  status->publish(s);
  if (!wait([&]{ return v->toPlainText().isEmpty(); })) return 5;
  rclcpp::shutdown();
  return 0;
}
