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
  Status s;
  s.task_id = 42;
  s.vision_token = 777;
  s.task_type = Status::TASK_PICK;
  s.pick_index = 1;
  s.target_id = 1;
  s.phase = Status::READY;
  Diagnostics d;
  d.task_id = s.task_id;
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
  if (!v || !p || !tabs || panel.findChildren<QPushButton *>().size() != 8) return 1;
  auto wait = [&](auto predicate)
  {
    for (int i = 0; i < 100; ++i)
    {
      app.processEvents();
      if (predicate()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  };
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
  if (!wait([&]{
    const auto text = p->toPlainText();
    return text.contains("#3 (-20°)") && text.contains("wrist · 180.0°") &&
           text.contains("跳变 <10>") && text.contains("绕行 1.25") && tabs->currentIndex() == 1 &&
           v->toPlainText().contains("110.0 mm") && v->toPlainText().contains("上次异常");
  })) return 3;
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
