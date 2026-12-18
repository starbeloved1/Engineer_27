#include "sim_controller/mtc_panel.hpp"

#include <algorithm>
#include <chrono>
#include <QGridLayout>
#include <QComboBox>
#include <QCheckBox>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QTabWidget>
#include <QTextBrowser>
#include <QScrollBar>
#include <QMap>
#include <cmath>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

namespace sim_controller
{
namespace
{
const std::array<const char *, 9> service_names{
    "plan", "plan_manual", "plan_place", "execute", "next_stage", "cancel", "replay", "start", "recover"};
const std::array<const char *, 9> button_names{
    "规划", "手动目标规划", "持矿存车规划", "执行", "下一阶段", "取消任务", "重播规划（仅预览）", "启动", "恢复 MTC"};
const std::array<const char *, 11> phase_names{
    "空闲", "规划中", "规划就绪", "执行中", "等待下一阶段", "成功", "失败", "已取消", "等待锁框", "视觉采样", "等待存矿"};
} // namespace

MtcPanel::MtcPanel(QWidget *parent) : rviz_common::Panel(parent)
{
  auto *layout = new QVBoxLayout(this);
  status_label_ = new QLabel("等待 MTC 状态", this);
  health_label_ = new QLabel("等待控制链心跳", this);
  detail_label_ = new QLabel(this);
  response_label_ = new QLabel(this);
  for (auto *label : {status_label_, health_label_, detail_label_, response_label_})
  {
    label->setWordWrap(true);
    label->setTextFormat(Qt::PlainText);
    layout->addWidget(label);
  }
  auto *buttons = new QGridLayout;
  for (size_t i = 0; i < commands_.size(); ++i)
  {
    auto *button = new QPushButton(QString::fromUtf8(button_names[i]), this);
    button->setObjectName(service_names[i]);
    button->setEnabled(false);
    commands_[i].button = button;
    buttons->addWidget(button, static_cast<int>(i / 2), static_cast<int>(i % 2));
    connect(button, &QPushButton::clicked, this, [this, i] {
      if (i == Recover && QMessageBox::question(this, "恢复 MTC",
          "已确认机械臂停止、下位机交还控制权并核实持矿状态？恢复后需重新启动任务。",
          QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes) return;
      request(i);
    });
  }
  layout->addLayout(buttons);
  recording_ = new QLabel("等待记录器", this);
  execution_ = new QLabel(this);
  execution_->setWordWrap(true);
  layout->addWidget(recording_);
  layout->addWidget(execution_);
  progress_ = new QLabel(this);
  progress_->setObjectName("pickQueue");
  progress_->setWordWrap(true);
  progress_->hide();
  layout->addWidget(progress_);
  auto *options = new QHBoxLayout;
  selection_ = new QComboBox(this);
  selection_->addItems({"跟随当前矿", "第 1 矿", "第 2 矿", "第 3 矿"});
  selection_->hide();
  details_ = new QCheckBox("展开规划详情", this);
  options->addWidget(selection_);
  options->addWidget(details_);
  layout->addLayout(options);
  connect(selection_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this] { showDiagnostics(); });
  connect(details_, &QCheckBox::toggled, this, [this] { showDiagnostics(); });
  tabs_ = new QTabWidget(this);
  auto page = [&](const QString &name) {
    auto *view = new QTextBrowser(tabs_);
    view->setObjectName(name);
    view->setFrameShape(QFrame::NoFrame);
    view->setMinimumHeight(125);
    tabs_->addTab(view, name);
    return view;
  };
  vision_ = page("视觉诊断");
  planning_ = page("规划诊断");
  layout->addWidget(tabs_, 1);
  showVision();
  showDiagnostics();
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]
  {
    if (!rclcpp::ok())
    {
      timer_->stop();
      for (auto &command : commands_) command.button->setEnabled(false);
      status_label_->setText("ROS 已关闭");
      return;
    }
    executor_->spin_some(std::chrono::milliseconds(1));
    if (std::chrono::steady_clock::now() - heartbeat_ > std::chrono::seconds(3))
      recording_->setText("<font color='#d97040'>记录器离线</font>");
    updateControls();
  });
}

MtcPanel::~MtcPanel()
{
  timer_->stop();
  if (executor_ && node_) executor_->remove_node(node_);
}

void MtcPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>(
      "engineer_mtc_rviz_panel", rclcpp::NodeOptions().use_global_arguments(false));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  for (size_t i = 0; i < commands_.size(); ++i)
    commands_[i].client = node_->create_client<Trigger>(
        std::string("/engineer_mtc/") + service_names[i]);
  health_subscription_ = node_->create_subscription<Health>(
      "/engineer_mtc/recovery_status", 1, [this](Health::ConstSharedPtr m) {
        last_health_ = std::chrono::steady_clock::now();
        health_ = *m;
        health_label_->setText(m->ready ? QStringLiteral("READY · 可接收下位机 START")
                                        : QString::fromStdString(m->message));
        health_label_->setStyleSheet(m->state >= Health::VERIFY_STOP ? "color:#e65b42;font-weight:bold" :
                                     m->state == Health::WAITING ? "color:#d99030" : "");
      });
  status_subscription_ = node_->create_subscription<Status>(
      "/engineer_mtc/task_status", rclcpp::QoS(1).reliable().transient_local(),
      [this](Status::ConstSharedPtr status) { updateStatus(*status); });
  diagnostics_subscription_ = node_->create_subscription<Diagnostics>(
      "/engineer_mtc/pick_diagnostics", rclcpp::QoS(16).reliable().transient_local(),
      [this](Diagnostics::ConstSharedPtr msg) {
        if (msg->pick_index >= reports_.size()) return;
        auto &old = reports_[msg->pick_index];
        if (old && old->task_id == msg->task_id && old->vision_token == msg->vision_token &&
            old->plan_attempt > msg->plan_attempt) return;
        old = msg;
        showDiagnostics();
      });
  queue_subscription_ = node_->create_subscription<Queue>(
      "/engineer_mtc/pick_queue_status", rclcpp::QoS(1).reliable().transient_local(),
      [this](Queue::ConstSharedPtr msg) { queue_ = msg; showQueue(); showDiagnostics(); });
  icp_subscription_ = node_->create_subscription<Icp>(
      "/vision/icp/object_poses/diagnostics", rclcpp::QoS(1).reliable().transient_local(),
      [this](Icp::ConstSharedPtr msg) {
        icp_ = msg;
        if (msg->reason != "ok") last_failure_ = msg;
        showVision();
      });
  recording_sub_ = node_->create_subscription<Recording>(
      "/diagnostic_recorder/status", 1, [this](Recording::ConstSharedPtr m) {
        heartbeat_ = std::chrono::steady_clock::now();
        recording_->setToolTip(QString::fromStdString(m->batch + "/" + m->current_task + " " + m->error));
        if (!m->enabled) recording_->setText("记录已关闭");
        else if (!m->recording) recording_->setText("<font color='#d97040'>记录异常</font>");
        else if (m->queue_size > 256 || m->dropped_events)
          recording_->setText(QString("<font color='#d97040'>记录队列 %1 · 累计丢失 %2</font>")
                              .arg(m->queue_size).arg(m->dropped_events));
        else recording_->setText("<font color='#42ad78'>记录正常</font>");
      });
  execution_sub_ = node_->create_subscription<Execution>(
      "/engineer_mtc/execution_diagnostics", 16, [this](Execution::ConstSharedPtr m) {
        if (m->task_id != status_.task_id || m->vision_token != status_.vision_token) return;
        execution_->setText(QString("第 %1 矿 · 阶段 %2 · 计划 %3 s / 实际 %4 s %5")
            .arg(std::max(1, int(m->pick_index))).arg(m->stage)
            .arg(m->planned_seconds, 0, 'f', 2).arg(m->elapsed_seconds, 0, 'f', 2)
            .arg(m->confirmed ? "" : "未确认"));
      });
  timer_->start(50);
}

void MtcPanel::request(size_t index)
{
  auto &command = commands_[index];
  if (!command.button->isEnabled() || command.pending) return;
  command.pending = true;
  command.started = std::chrono::steady_clock::now();
  response_label_->setText(QString("等待服务返回 %1").arg(service_names[index]));
  updateControls();
  try
  {
    const auto request = command.client->async_send_request(std::make_shared<Trigger::Request>(),
        [this, index](rclcpp::Client<Trigger>::SharedFuture future)
        {
          commands_[index].pending = false;
          try
          {
            const auto response = future.get();
            response_label_->setText(QString("%1 %2\n%3")
                .arg(service_names[index])
                .arg(response->success ? "已受理" : "未完成")
                .arg(QString::fromStdString(response->message)));
          }
          catch (const std::exception &error)
          {
            response_label_->setText(QString::fromUtf8(error.what()));
          }
          updateControls();
        });
    command.request_id = request.request_id;
  }
  catch (const std::exception &error)
  {
    command.pending = false;
    response_label_->setText(QString::fromUtf8(error.what()));
    updateControls();
  }
}

namespace
{
QString number(double value, int digits = 1)
{
  return std::isfinite(value) ? QString::number(value, 'f', digits) : QStringLiteral("—");
}

QString reasonText(const std::string &reason)
{
  static const QMap<QString, QString> reasons{
      {"ok", "通过"}, {"geometry", "布局几何不成立"}, {"axis", "轴线偏差超限"},
      {"radius_or_position", "半径或位置不符"}, {"ambiguous_layout", "布局存在多解"},
      {"unstable", "矿位偏移超限，重新累计"}, {"duplicate_or_complete", "重复帧或已完成"},
      {"too_few_observations", "有效矿数量不足"}, {"registration", "配准未通过"},
      {"input", "输入不可用"}, {"frame_mismatch", "相机与检测坐标系不一致"},
      {"projection_tf", "缺少投影变换"}, {"base_tf", "缺少基座变换"},
      {"worker", "配准异常"}, {"stale", "解算结果已过期"}, {"index", "目标框不存在"},
      {"invalid_box", "无效框"}, {"points", "点数不足"}, {"convergence", "未收敛"},
      {"no_inliers", "无内点"}, {"rmse", "误差超限"}, {"inliers", "内点率低"},
      {"coverage", "轴向覆盖不足"}};
  const auto key = QString::fromStdString(reason);
  return reasons.value(key, key.toHtmlEscaped());
}

void renderDiagnostics(QTextBrowser *view, const QString &html, bool reset)
{
  const int offset = reset ? 0 : view->verticalScrollBar()->value();
  view->setHtml(html);
  view->verticalScrollBar()->setValue(offset);
}
} // namespace

void MtcPanel::showVision()
{
  if (status_.task_type != Status::TASK_PICK || !status_.vision_token ||
      !icp_ || status_.vision_token != icp_->token)
  {
    vision_->clear();
    vision_->setPlaceholderText(status_.task_type == Status::TASK_PICK && status_.vision_token ?
        "本轮尚未收到 ICP 帧，请检查锁框和点云输入。" : "取矿锁框后显示 ICP 结果。");
    return;
  }
  const auto &d = *icp_;
  const int accepted = std::count_if(d.rois.begin(), d.rois.end(), [](const auto &r) { return r.accepted; });
  QString html = QString("<b>检测 %1 · 配准通过 %2/%3 · 并行 %4</b><br>整帧 %5 ms · %6")
      .arg(d.detections).arg(accepted).arg(d.rois.size()).arg(d.workers)
      .arg(number(d.frame_ms), reasonText(d.reason));
  if (!d.detail.empty()) html += "<br>" + QString::fromStdString(d.detail).toHtmlEscaped();
  if (d.samples_required)
  {
    html += QString("<p><b>六矿布局 · 采样 %1/%2</b>").arg(d.samples).arg(d.samples_required);
    if (d.layout_fitted)
    {
      QStringList ids;
      for (size_t i = 0; i < d.observed.size(); ++i)
        if (d.observed[i]) ids << QString::number(i);
      html += QString("<br>实测矿位 %1<br>半径 %2 mm · 残差 %3 mm")
          .arg(ids.join("、"), number(d.radius * 1000), number(d.fitting_error * 1000));
    }
    if (d.layout_fitted || d.reason == "axis")
      html += QString("<br>最大轴线偏差 %1°").arg(number(d.max_axis_deg));
    html += "</p>";
  }
  if (last_failure_ && last_failure_->token == d.token && last_failure_ != icp_)
  {
    html += "<p><b>上次异常</b> · " + reasonText(last_failure_->reason);
    for (const auto &r : last_failure_->rois)
      if (!r.accepted) html += QString(" · 框 %1 %2").arg(r.roi_id).arg(reasonText(r.reason));
    html += "</p>";
  }
  if (!d.rois.empty())
  {
    html += "<table width='100%' cellspacing='2'><tr><th>框</th><th>点数</th><th>误差 mm</th>"
            "<th>内点</th><th>覆盖</th><th>ms</th></tr>";
    for (const auto &r : d.rois)
    {
      html += QString("<tr align='center'><td>%1</td><td>%2</td><td>%3</td>"
                      "<td>%4%</td><td>%5%</td><td>%6</td></tr>")
          .arg(r.roi_id).arg(r.voxel_points).arg(number(r.rmse * 1000), number(r.inlier_ratio * 100, 0),
              number(r.axis_coverage * 100, 0), number(r.total_ms));
      if (!r.accepted)
        html += QString("<tr><td colspan='6'><b>框 %1 · %2</b></td></tr>").arg(r.roi_id).arg(reasonText(r.reason));
    }
    html += "</table>";
  }
  html += QString("<p>转换 %1 · 投影 %2 · 布局 %3 ms</p>")
      .arg(number(d.conversion_ms), number(d.projection_ms), number(d.layout_ms));
  for (const auto &r : d.rois)
  {
    html += QString("<p><b>框 %1 · %2</b> · %3<br>原始 %4 → SOR %5 → 体素 %6")
        .arg(r.roi_id).arg(reasonText(r.reason), QString::fromStdString(r.initialization).toHtmlEscaped())
        .arg(r.raw_points).arg(r.sor_points).arg(r.voxel_points);
    if (r.attempts)
      html += QString("<br>尝试 %1 · 迭代 %2 · %3<br>截断误差 %4 mm")
          .arg(r.attempts).arg(r.iterations).arg(r.converged ? "已收敛" : "未收敛")
          .arg(number(r.capped_rmse * 1000));
    html += QString("<br>提取 %1 · 滤波 %2 ms<br>PCA %3 · ICP %4 ms</p>")
        .arg(number(r.extract_ms), number(r.filter_ms), number(r.pca_ms), number(r.icp_ms));
  }
  renderDiagnostics(vision_, html, vision_->document()->isEmpty());
}

void MtcPanel::showQueue()
{
  const bool visible = status_.multi_target && queue_ && queue_->task_id == status_.task_id &&
                       queue_->vision_token == status_.vision_token;
  selection_->setVisible(visible);
  progress_->setVisible(visible);
  if (!visible) return;
  static const QStringList states{"待规划", "规划中", "已就绪", "执行中", "已完成", "失败", "失效", "已取消"};
  static const QStringList colors{"#999999", "#2980b9", "#219653", "#2980b9", "#219653",
                                  "#e74c3c", "#da8417", "#999999"};
  QStringList lines;
  for (const auto &s : queue_->plans)
  {
    const auto source = s.planning_source == Diagnostics::REPLAN ? "重算" :
                        s.cache_hit ? "命中" : s.planning_source == Diagnostics::BACKGROUND ? "后台" : "";
    QString line = QString("%1 矿位 %2 · <b style='color:%3'>%4 %5</b>")
        .arg(s.pick_index == status_.pick_index ? "▶" : "　").arg(s.target_id)
        .arg(colors.value(s.state), source, states.value(s.state));
    if (s.plan_attempt) line += QString(" · %1 条 · %2 s").arg(s.candidates).arg(number(s.planning_seconds, 2));
    if (s.state == s.FAILED) line += " · " + QString::fromStdString(s.message).left(75).toHtmlEscaped();
    lines << line;
  }
  progress_->setText(lines.join("<br>"));
}

void MtcPanel::showDiagnostics()
{
  const size_t index = status_.multi_target && selection_->currentIndex()
                         ? selection_->currentIndex() : status_.pick_index;
  auto report = index < reports_.size() ? reports_[index] : nullptr;
  if (report && index && queue_ && queue_->task_id == status_.task_id &&
      queue_->vision_token == status_.vision_token && index <= queue_->plans.size())
  {
    const auto &slot = queue_->plans[index - 1];
    if (slot.plan_attempt > report->plan_attempt || slot.state == slot.INVALIDATED) report.reset();
  }
  if (!report || status_.task_type != Status::TASK_PICK ||
      status_.task_id != report->task_id || status_.vision_token != report->vision_token)
  {
    planning_->clear();
    planning_->setPlaceholderText("当前矿位尚无规划结果。");
    return;
  }
  const auto &d = *report;
  QString html = QString("<b>矿位 %1 · %2 s · 完整 %3</b><br>方向 %4 · 唯一 IK %5/%6"
                         "<br>接近 %7 · 拔离 %8 · OMPL %9/%10")
      .arg(d.target_id).arg(number(d.elapsed, 2)).arg(d.candidates).arg(d.directions)
      .arg(d.ik_unique).arg(d.ik_total).arg(d.approach_ok).arg(d.extract_ok).arg(d.ompl_ok).arg(d.ompl_attempts);
  if (!d.failures.empty()) html += "<br>筛除 · " + QString::fromStdString(d.failures).toHtmlEscaped();
  if (d.final_report && d.selected_id)
    html += QString("<br>选中 #%1 · %2° · 代价 %3").arg(d.selected_id)
        .arg(number(d.angle_deg, 0), number(d.cost, 3));
  for (const auto &candidate : d.paths)
    if (candidate.id == d.selected_id && candidate.motion_seconds > 0.)
      html += QString("<br>预计动作 %1 s").arg(number(candidate.motion_seconds, 2));
  if (details_->isChecked())
  {
    html += QString("<br>第 %1 次 · 预算 %2 s · %3").arg(d.plan_attempt)
        .arg(number(d.time_budget, 1), QString::fromStdString(d.stop_reason).toHtmlEscaped());
    html += QString("<p><b>阶段耗时（秒）</b><br>IK %1 · 直线段 %2 · OMPL %3</p>")
        .arg(number(d.ik_seconds, 2), number(d.tail_seconds, 2), number(d.ompl_seconds, 2));
    if (d.selected_id)
    {
      html += QString("<p><b>选中 #%1 (%2°)</b> · 代价 %3<br>直线段最大关节步长 %4°"
                      "<br>预抓取 TCP 路长 / 直距<br>%5 / %6 mm · 绕行 %7</p>")
          .arg(d.selected_id).arg(number(d.angle_deg, 0)).arg(number(d.cost, 3), number(d.max_step_deg, 2),
              number(d.tcp_length * 1000), number(d.tcp_distance * 1000),
              d.tcp_distance > 1e-8 ? number(d.detour_ratio, 2) : QStringLiteral("—"));
      if (!d.joint_travel_rad.empty()) html += "<b>预抓取累计关节行程</b>";
      for (size_t i = 0; i < d.joint_travel_rad.size(); ++i)
      {
        const auto name = i < d.joint_names.size() ? QString::fromStdString(d.joint_names[i]).toHtmlEscaped()
                                                   : QString("J%1").arg(i + 1);
        html += QString("<br>%1 · %2°").arg(name, number(d.joint_travel_rad[i] * 180.0 / M_PI));
      }
    }
    if (!d.examples.empty()) html += "<p><b>诊断样例</b> · 基础接触未必导致拒绝</p>";
    for (const auto &item : d.examples)
      html += "<p>" + QString::fromStdString(item).toHtmlEscaped().replace("\n", "<br>") + "</p>";
  }
  const bool first = planning_->document()->isEmpty();
  if (first && index == status_.pick_index && !selection_->currentIndex()) tabs_->setCurrentIndex(1);
  renderDiagnostics(planning_, html, first);
}

void MtcPanel::updateStatus(const Status &status)
{
  if (status.task_id != status_.task_id || status.vision_token != status_.vision_token)
    execution_->clear();
  const bool changed = !status_received_ || status_.task_id != status.task_id ||
                       status_.vision_token != status.vision_token;
  const bool next_pick = changed || status_.pick_index != status.pick_index;
  status_ = status;
  if (changed) {
    selection_->setCurrentIndex(0);
    tabs_->setCurrentIndex(status.vision_token && status.task_type == Status::TASK_PICK ? 0 : 1);
    showVision();
  }
  showQueue();
  if (next_pick) showDiagnostics();
  status_received_ = true;
  const auto phase = status.phase < phase_names.size() ? phase_names[status.phase] : "未知状态";
  const char *task = status.task_type == Status::TASK_PICK ? "取矿" :
                     status.task_type == Status::TASK_PLACE ? "存矿" :
                     status.task_type == Status::TASK_EXCHANGE ? "兑矿" : "无任务";
  status_label_->setText(QString("%5 · 任务 %1 · 阶段 %2 · %3 · %4")
      .arg(static_cast<qulonglong>(status.task_id)).arg(status.stage)
      .arg(phase).arg(QString::fromStdString(status.execution_mode)).arg(task));
  if (status.multi_target)
    status_label_->setText(status_label_->text() + QString(" · 第 %1/%2 个 · 矿位 %3")
        .arg(status.pick_index).arg(status.pick_total).arg(status.target_id));
  detail_label_->setText(QString("%1 · mode %2 · 视觉%3 · 采样 %4/%5\n%6")
      .arg(status.automatic ? "自动" : "手动").arg(status.hardware_mode)
      .arg(status.vision_ready ? "就绪" : "未就绪").arg(status.samples)
      .arg(status.samples_required).arg(QString::fromStdString(status.message)));
  updateControls();
}

void MtcPanel::updateControls()
{
  for (auto &command : commands_)
    if (command.pending && (!command.client->service_is_ready() ||
        std::chrono::steady_clock::now() - command.started > std::chrono::seconds(120)))
    {
      command.client->remove_pending_request(command.request_id);
      command.pending = false;
      response_label_->setText("服务断开或等待超过 120 秒；请求等待已清除，后台任务不会自动取消。请查看任务状态，必要时点击取消任务。");
    }
  const bool pending = std::any_of(commands_.begin(), commands_.end(),
      [](const Command &command) { return command.pending; });
  const bool working = status_.phase == Status::WAITING_TARGET ||
      status_.phase == Status::WAITING_STORAGE || status_.phase == Status::SAMPLING || status_.phase == Status::PLANNING || status_.phase == Status::EXECUTING;
  const bool waiting = status_.phase == Status::WAITING_NEXT;
  const bool offline = std::chrono::steady_clock::now() - last_health_ > std::chrono::seconds(2);
  if (offline)
  {
    health_label_->setText("MTC 心跳中断，请检查节点和通信");
    health_label_->setStyleSheet("color:#e65b42;font-weight:bold");
  }
  const bool locked = offline || health_.state >= Health::VERIFY_STOP;
  const bool idle = status_received_ && !pending && !working && !waiting && status_.phase != Status::READY;
  const bool available = idle && !locked && !health_.start_pending;
  const bool test = available && !status_.automatic && status_.hardware_mode == 2;
  const std::array<bool, CommandCount> allowed{
      available && !status_.automatic && status_.vision_ready, test, test,
      !locked && !status_.automatic && status_received_ && !pending && status_.phase == Status::READY,
      !locked && !status_.automatic && status_received_ && !pending && waiting && status_.execution_mode == "step",
      health_.start_pending || pending || working || waiting || (status_received_ && status_.phase == Status::READY),
      status_received_ && !pending && !working && status_.phase != Status::IDLE,
      available && status_.automatic && status_.vision_ready,
      idle && !offline && health_.state == Health::VERIFY_STOP};
  for (size_t i = 0; i < commands_.size(); ++i)
  {
    const auto &command = commands_[i];
    command.button->setEnabled(allowed[i] && !command.pending && command.client &&
                              command.client->service_is_ready());
  }
}
} // namespace sim_controller

PLUGINLIB_EXPORT_CLASS(sim_controller::MtcPanel, rviz_common::Panel)
