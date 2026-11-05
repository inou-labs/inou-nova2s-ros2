#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "grinding_nova2s_driver/feedback.hpp"

using namespace grinding_nova2s_driver;

namespace
{
std::vector<std::uint8_t> packet(const Feedback & f)
{
  std::vector<std::uint8_t> bytes(kFeedbackBytes);
  encode_feedback(f, bytes.data());
  return bytes;
}

Feedback sample()
{
  Feedback f;
  f.robot_mode = 5;
  f.q_actual_deg = {10.0, -20.0, 30.0, -40.0, 50.0, -60.0};
  f.qd_actual_deg_s = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  f.enable_status = 1;
  f.robot_type = 162;
  f.current_command_id = 1234;
  return f;
}
}  // namespace

TEST(Feedback, ReadsTheFieldsAtTheVendorsOffsets)
{
  auto bytes = packet(sample());
  // The vendor's offsets, written independently of encode_feedback.
  double j1;
  std::memcpy(&j1, bytes.data() + 432, 8);
  EXPECT_DOUBLE_EQ(j1, 10.0);
  EXPECT_EQ(bytes[1031], 162);
  std::uint16_t size;
  std::memcpy(&size, bytes.data(), 2);
  EXPECT_EQ(size, 1440);

  std::string why;
  auto f = decode_feedback(bytes.data(), bytes.size(), &why);
  ASSERT_TRUE(f) << why;
  EXPECT_EQ(f->robot_mode, 5u);
  EXPECT_DOUBLE_EQ(f->q_actual_deg[5], -60.0);
  EXPECT_DOUBLE_EQ(f->qd_actual_deg_s[2], 0.3);
  EXPECT_EQ(f->robot_type, 162);
  EXPECT_EQ(f->current_command_id, 1234u);
}

TEST(Feedback, RefusesAPacketWithoutTheStructureCheck)
{
  auto bytes = packet(sample());
  bytes[48] ^= 0xff;
  std::string why;
  EXPECT_FALSE(decode_feedback(bytes.data(), bytes.size(), &why));
  EXPECT_NE(why.find("structure check"), std::string::npos);
}

TEST(Feedback, RefusesTheWrongDeclaredSizeAndShortInput)
{
  auto bytes = packet(sample());
  std::string why;
  EXPECT_FALSE(decode_feedback(bytes.data(), 1000, &why));
  bytes[0] = 0x00;
  EXPECT_FALSE(decode_feedback(bytes.data(), bytes.size(), &why));
}

TEST(Feedback, RefusesAnglesThatAreNotAngles)
{
  Feedback f = sample();
  f.q_actual_deg[3] = std::nan("");
  auto bytes = packet(f);
  std::string why;
  EXPECT_FALSE(decode_feedback(bytes.data(), bytes.size(), &why));
}

TEST(Feedback, FindsAPacketBoundaryInsideAStream)
{
  std::vector<std::uint8_t> stream(37, 0xaa);
  // A decoy: 1440 declared, no structure check.
  stream.push_back(0xa0);
  stream.push_back(0x05);
  auto p = packet(sample());
  stream.insert(stream.end(), p.begin(), p.end());
  EXPECT_EQ(find_feedback(stream.data(), stream.size()), 39);
  EXPECT_EQ(find_feedback(stream.data(), 39 + 1439), -1);
}
