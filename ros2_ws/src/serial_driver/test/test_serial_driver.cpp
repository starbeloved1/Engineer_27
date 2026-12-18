#include "serial_driver/protocol.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>

namespace serial_driver
{
TEST(Protocol, JointOffsets)
{
  JointValues joints{};
  joints[0] = 4550 * kAngleUnit;
  joints[1] = -3025 * kAngleUnit;
  joints[5] = -kPi;
  joints[6] = kGripperOpen;
  const auto tx = encodeCommand(joints);
  EXPECT_EQ(tx[2], 0x11);
  EXPECT_EQ(tx[3], 0xc6);
  EXPECT_EQ(tx[4], 0xf4);
  EXPECT_EQ(tx[5], 0x2f);
  EXPECT_EQ(tx[12], 0xb9);
  EXPECT_EQ(tx[13], 0xb0);
  EXPECT_EQ(tx[14], 0);
  Feedback f;
  f.position = joints;
  f.velocity[0] = -3050 * kAngleUnit;
  f.grip = 1;
  f.grip_state = 1;
  f.mode = 2;
  const auto rx = encodeFeedback(f);
  EXPECT_EQ(rx[14], 0xf4);
  EXPECT_EQ(rx[15], 0x16);
  EXPECT_EQ(rx[26], 1);
  EXPECT_EQ(rx[27], 1);
  EXPECT_EQ(rx[28], 2);
  joints[0] = kPi + .1;
  EXPECT_THROW(encodeCommand(joints), std::invalid_argument);
}

TEST(Protocol, StorageBytesAndChecksum)
{
  for (uint8_t round : {0, 1, 2})
  {
    auto tx = encodeCommand(JointValues{}, round);
    EXPECT_EQ(tx.size(), 19u);
    EXPECT_EQ(tx[14], 1);
    EXPECT_EQ(tx[15], round);
    EXPECT_EQ(tx[16], 0);
    EXPECT_EQ(tx[17], 1 + round);
    EXPECT_EQ(tx[18], 13);
    JointValues q{};
    uint8_t decoded = 99;
    ASSERT_TRUE(decodeCommand(tx, q, decoded));
    EXPECT_EQ(decoded, round);
    tx[15] ^= 1;
    EXPECT_FALSE(decodeCommand(tx, q, decoded));
    Feedback f;
    f.mode = 2;
    f.grip_state = 1;
    f.store_done = round;
    auto rx = encodeFeedback(f);
    EXPECT_EQ(rx.size(), 33u);
    EXPECT_EQ(rx[29], round);
    EXPECT_EQ(rx[30], 0);
    EXPECT_EQ(rx[31], 3 + round);
    EXPECT_EQ(rx[32], 13);
    Feedback parsed;
    ASSERT_TRUE(decodeFeedback(rx.data(), rx.size(), parsed));
    EXPECT_EQ(parsed.store_done, round);
    rx[29] = 3;
    rx[31] = 6;
    EXPECT_FALSE(decodeFeedback(rx.data(), rx.size(), parsed));
  }
  EXPECT_THROW(encodeCommand(JointValues{}, 3), std::invalid_argument);
}

TEST(Protocol, Ready)
{
  JointValues q{};
  auto tx = encodeCommand(q, 0, true);
  uint8_t round = 99;
  bool ready = false;
  EXPECT_EQ(tx[16], 1);
  EXPECT_EQ(tx[17], 2);
  ASSERT_TRUE(decodeCommand(tx, q, round, &ready));
  EXPECT_TRUE(ready);
  EXPECT_EQ(encodeCommand(q, 1, true)[16], 0);
  tx[16] = 2;
  tx[17] = checksum(tx.data()+2, 15);
  EXPECT_FALSE(decodeCommand(tx, q, round));
}

TEST(Protocol, BinaryGrip)
{
  JointValues q{}, decoded{};
  uint8_t round{};
  Feedback f, parsed;
  for (double aperture : {0., .002, .005, .009, kGripperOpen})
  {
    q[6] = aperture;
    auto tx = encodeCommand(q);
    EXPECT_EQ(tx[14], aperture <= .005 ? 1 : 0);
    ASSERT_TRUE(decodeCommand(tx, decoded, round));
    f.grip = tx[14];
    auto rx = encodeFeedback(f);
    ASSERT_TRUE(decodeFeedback(rx.data(), rx.size(), parsed));
    EXPECT_DOUBLE_EQ(decoded[6], f.grip ? 0. : kGripperOpen);
    EXPECT_DOUBLE_EQ(parsed.position[6], decoded[6]);
    tx[14] = 255;
    tx[17] = checksum(tx.data()+2, 15);
    EXPECT_FALSE(decodeCommand(tx, decoded, round));
    rx[26] = 2;
    rx[31] = checksum(rx.data()+2, 29);
    EXPECT_FALSE(decodeFeedback(rx.data(), rx.size(), parsed));
  }
  f.grip = 255;
  EXPECT_THROW(encodeFeedback(f), std::invalid_argument);
}

TEST(Protocol, StartByte)
{
  Feedback f, decoded;
  f.mode = 2;
  f.start = 1;
  auto rx = encodeFeedback(f);
  EXPECT_EQ(rx[30], 1);
  EXPECT_EQ(rx[31], 3);
  ASSERT_TRUE(decodeFeedback(rx.data(), rx.size(), decoded));
  EXPECT_EQ(decoded.start, 1);
  rx[30] = 0;  // 未更新校验
  EXPECT_FALSE(decodeFeedback(rx.data(), rx.size(), decoded));
  rx[30] = 2;
  rx[31] = 4;
  EXPECT_FALSE(decodeFeedback(rx.data(), rx.size(), decoded));
  f.start = 2;
  EXPECT_THROW(encodeFeedback(f), std::invalid_argument);
}

TEST(Protocol, StreamRecoveryAndOldFrameRejection)
{
  auto rx = encodeFeedback(Feedback{});
  FeedbackParser parser;
  auto bad = rx;
  bad[5] ^= 1;
  EXPECT_TRUE(parser.append(bad.data(), bad.size()).empty());
  EXPECT_TRUE(parser.append(rx.data(), 6).empty());
  std::vector<uint8_t> rest(rx.data()+6, rx.data()+rx.size());
  rest.insert(rest.end(), rx.data(), rx.data()+rx.size());
  EXPECT_EQ(parser.append(rest.data(), rest.size()).size(), 2u);
  EXPECT_EQ(parser.rejected(), 1u);

  std::array<uint8_t, 32> old{};
  old[0] = 0x55;
  old[1] = 0xaa;
  old[31] = 13;
  Feedback feedback;
  EXPECT_FALSE(decodeFeedback(old.data(), old.size(), feedback));
  for (int i = 0; i < 3; ++i)
    EXPECT_TRUE(parser.append(old.data(), old.size()).empty());
  EXPECT_EQ(parser.append(rx.data(), rx.size()).size(), 1u);
}
} // namespace serial_driver
