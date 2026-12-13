#include "engineer_mtc/multi_pick/workflow.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/parameters.hpp"
#include <set>

namespace engineer_mtc
{
using Status = MtcRuntime::Status;
using Hardware = engineer_msg::msg::HardwareStatus;
using Clock = std::chrono::steady_clock;

MultiPickWorkflow::MultiPickWorkflow(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback)
    : node_(node), runtime_(runtime), feedback_(feedback)
{
  enabled_ = parameters::read(node, "pick.multi_target", false);
  order_ = parameters::read(node, "pick.pick_order", std::vector<int64_t>{1, 2, 4});
  timeout_ = parameters::positive(node, "pick.storage_timeout", 10.);
  std::set<int64_t> ids(order_.begin(), order_.end());
  if (order_.size() != 3 || ids.size() != 3 || *ids.begin() < 0 || *ids.rbegin() > 5)
    throw std::invalid_argument("pick.pick_order 需要三个不同的 0～5 矿位");
  if (enabled_)
    requests_ = node.create_publisher<Request>("/serial_driver/storage_request", 10);
}

bool MultiPickWorkflow::available()
{
  std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
  return requests_ && requests_->get_subscription_count() && runtime_.hardware_ &&
         runtime_.hardware_->storage_state != Hardware::STORING;
}

void MultiPickWorkflow::begin(Layout::ConstSharedPtr layout)
{
  layout_ = std::move(layout);
  index_ = 0;
}

geometry_msgs::msg::PoseStamped MultiPickWorkflow::currentTarget()
{
  if (!rclcpp::ok() || runtime_.session.cancel_requested)
    throw std::runtime_error("取矿取消");
  const auto id = order_.at(index_);
  geometry_msgs::msg::PoseStamped target;
  target.header = layout_->header;
  target.pose = layout_->poses.at(id);
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    auto &s = runtime_.status_;
    s.pick_index = index_ + 1;
    s.target_id = id;
    s.target_valid = false;
  }
  feedback_.setStatus(Status::PLANNING, 0, "规划矿位 " + std::to_string(id));
  return target;
}

void MultiPickWorkflow::storeAndAdvance()
{
  Request request;
  request.session = layout_->token;
  request.round = index_ + 1;
  {
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    request.task_id = runtime_.status_.task_id;
  }
  store(request);
  ++index_;
}

void MultiPickWorkflow::store(Request request)
{
  if (runtime_.session.cancel_requested)
    throw std::runtime_error("存矿前取消");
  feedback_.setStatus(Status::WAITING_STORAGE, 0,
                      "等待下位机存矿 " + std::to_string(request.round));
  const auto deadline = Clock::now() + std::chrono::duration<double>(timeout_);
  auto resend = Clock::time_point{};
  bool detached = false;
  rclcpp::Time stored_at(0, 0, node_.get_clock()->get_clock_type());
  try
  {
    while (rclcpp::ok() && !runtime_.session.cancel_requested)
    {
      const auto now = Clock::now();
      if (now >= deadline)
        throw std::runtime_error("等待存矿完成或控制器交还超时");
      Hardware::ConstSharedPtr h;
      bool joints_ready;
      {
        std::lock_guard<std::mutex> lock(runtime_.input_mutex_);
        h = runtime_.hardware_;
        if (!h || !h->feedback_valid || h->faulted || h->mode != 2 ||
            h->control_epoch != runtime_.session.required_epoch || (h->gripper_state & 6) ||
            std::chrono::duration<double>(now - runtime_.hardware_received_).count() >
                runtime_.hardware_timeout_ ||
            std::abs((node_.now() - rclcpp::Time(h->header.stamp)).seconds()) >
                runtime_.hardware_timeout_)
          throw std::runtime_error("存矿期间硬件状态异常");
        joints_ready =
            detached && runtime_.joints_ &&
            rclcpp::Time(runtime_.joints_->header.stamp) >= stored_at &&
            std::abs((node_.now() - rclcpp::Time(runtime_.joints_->header.stamp)).seconds()) <=
                runtime_.max_joint_age_;
      }
      const bool match = h->storage_session == request.session &&
                         h->storage_task_id == request.task_id && h->storage_round == request.round;
      if (match && (h->storage_state == Hardware::STORAGE_FAILED ||
                    h->storage_state == Hardware::STORAGE_CANCELED))
        throw std::runtime_error("下位机存矿失败或取消");
      if (match && h->storage_state == Hardware::STORED)
      {
        if (!detached)
        {
          stored_at = h->header.stamp;
          runtime_.energy_->releaseStored(runtime_.robot_.tip);
          detached = true;
          {
            std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
            runtime_.status_.object_attached = false;
          }
          feedback_.publishStatus();
        }
        if (h->tx_enabled && joints_ready)
          return;
      }
      else if (!match && !detached && now >= resend)
      {
        requests_->publish(request);
        resend = now + std::chrono::milliseconds(200);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    throw std::runtime_error("等待存矿时取消");
  }
  catch (...)
  {
    request.cancel = true;
    if (rclcpp::ok())
      requests_->publish(request);
    throw;
  }
}
} // namespace engineer_mtc
