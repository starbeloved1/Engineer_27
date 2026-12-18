#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace serial_driver
{
inline constexpr bool isAutomaticMode(uint8_t mode)
{
  return mode == 2 || mode == 3;
}
constexpr size_t kArmJoints = 6;
constexpr size_t kJoints = 7;
constexpr size_t kTxSize = 19;
constexpr size_t kRxSize = 33;
constexpr uint8_t kMaxRound = 2;
constexpr double kPi = 3.14159265358979323846;
constexpr double kAngleUnit = kPi / 18000.0;
constexpr double kGripperOpen = 0.01;
using JointValues = std::array<double, kJoints>;
using TxFrame = std::array<uint8_t, kTxSize>;
using RxFrame = std::array<uint8_t, kRxSize>;
struct Feedback
{
  JointValues position{}, velocity{};
  uint8_t grip = 0, grip_state = 0, mode = 0, store_done = 0, start = 0;
};
uint8_t checksum(const uint8_t *data, size_t size);
TxFrame encodeCommand(const JointValues &position, uint8_t pick_done = 0, bool ready = false);
bool decodeCommand(const TxFrame &frame, JointValues &position, uint8_t &pick_done, bool *ready = nullptr);
RxFrame encodeFeedback(const Feedback &feedback);
// 严格校验帧头、帧尾、累加和及位置范围；未知 mode 仍解码，交给控制权逻辑处理。
bool decodeFeedback(const uint8_t *frame, size_t size, Feedback &feedback);
class FeedbackParser
{
public:
  std::vector<Feedback> append(const uint8_t *data, size_t size);
  void clear();
  uint64_t rejected() const
  {
    return rejected_;
  }

private:
  std::vector<uint8_t> buffer_;
  uint64_t rejected_ = 0;
};
} // namespace serial_driver
