#pragma once
#include "serial_driver/protocol.hpp"
#include "serial_driver/serial_port.hpp"
#include <atomic>
#include <engineer_msg/msg/storage_request.hpp>
#include <chrono>
#include <condition_variable>
#include <hardware_interface/system_interface.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <engineer_msg/msg/hardware_status.hpp>
#include <engineer_msg/msg/recovery_status.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <thread>

namespace serial_driver
{
class EngineerHardware : public hardware_interface::SystemInterface
{
public:
  ~EngineerHardware() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
private:
  using Clock = std::chrono::steady_clock;
  void timeoutLocked(bool stalled = false);
  Clock::time_point last_write_{};
  bool recovering_ = false;
  Clock::time_point stable_since_{};
  JointValues stable_position_{};
  using Health = engineer_msg::msg::RecoveryStatus;
  rclcpp::Subscription<Health>::SharedPtr health_sub_;
  Clock::time_point ready_until_{};
  bool readyLocked() const;
  bool freshLocked() const;
  bool enabledLocked() const;
  unsigned interfaceMask(const std::vector<std::string> &) const;
  std::string openAutomaticPort();
  void stopWorkers();
  void receiveLoop();
  void transmitLoop();
  void statusLoop();
  void receiveBytesLocked(const uint8_t *, size_t);
  void acceptFeedbackLocked(const Feedback &);
  void publishStatus(bool &fault_reported);
  void failLocked(const std::string &);
  void validatePositions(const JointValues &) const;

  JointValues position_{}, velocity_{}, command_{}, lower_{}, upper_{}, initial_{};
  JointValues target_{};
  bool mock_ = true, active_ = false, received_ = false, faulted_ = false, require_stop_ = false;
  unsigned claimed_ = 0;
  using Request = engineer_msg::msg::StorageRequest;
  using Status = engineer_msg::msg::HardwareStatus;
  void storageRequest(const Request &request);
  void updateStorageLocked();
  rclcpp::Subscription<Request>::SharedPtr storage_sub_;
  enum class Handoff { Idle, Releasing, Requested, Acknowledged, Clearing };
  Handoff handoff_ = Handoff::Idle;
  uint8_t storageSignalLocked();
  Request storage_;
  uint8_t storage_state_ = Status::STORAGE_IDLE;
  double storage_seconds_ = .8;
  int fail_round_ = 0;
  Clock::time_point storage_begin_{};
  JointValues storage_from_{}, storage_end_[2]{};
  std::atomic<uint8_t> mock_mode_{2};
  double receive_timeout_ = .1, startup_timeout_ = 3., tx_rate_ = 20., feedback_rate_ = 50.;
  int baud_ = 115200;
  std::string port_name_ = "/dev/ttyUSB0", error_;
  Feedback feedback_;
  Feedback mock_feedback_;
  uint64_t epoch_ = 0, read_epoch_ = 0, target_epoch_ = 0, rx_frames_ = 0, tx_frames_ = 0;
  uint64_t rejected_frames_ = 0, start_sequence_ = 0;
  Clock::time_point last_rx_{};
  Clock::time_point last_mock_tx_{};
  builtin_interfaces::msg::Time feedback_stamp_;
  SerialPort port_;
  FeedbackParser parser_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::atomic<bool> running_{false};
  std::thread receive_worker_, transmit_worker_, status_worker_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<engineer_msg::msg::HardwareStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mock_sub_, mock_start_sub_;
};
} // namespace serial_driver
