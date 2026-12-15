#pragma once
#include "engineer_mtc/node/mtc_runtime.hpp"
#include <engineer_msg/msg/mineral_layout.hpp>
#include <engineer_msg/msg/storage_request.hpp>

namespace engineer_mtc
{
class MtcFeedback;
class MultiPickWorkflow
{
public:
  using Layout = engineer_msg::msg::MineralLayout;
  using Request = engineer_msg::msg::StorageRequest;
  MultiPickWorkflow(rclcpp::Node &node, MtcRuntime &runtime, MtcFeedback &feedback);
  bool enabled() const { return enabled_; }
  bool available();
  // 单次 plan/start 持有一份快照，跨多次 execute/next_stage 保留当前矿序号。
  void begin(Layout::ConstSharedPtr layout);
  void reset() { layout_.reset(); }
  bool active() const { return static_cast<bool>(layout_); }
  size_t index() const { return index_; }
  const auto &order() const { return order_; }
  bool last() const { return index_ + 1 == order_.size(); }
  geometry_msgs::msg::PoseStamped currentTarget();
  void storeAndAdvance();

private:
  void store(Request request);
  rclcpp::Node &node_;
  MtcRuntime &runtime_;
  MtcFeedback &feedback_;
  Layout::ConstSharedPtr layout_;
  size_t index_{0};
  bool enabled_;
  std::vector<int64_t> order_;
  double timeout_;
  rclcpp::Publisher<Request>::SharedPtr requests_;
};
} // namespace engineer_mtc
