#include <gtest/gtest.h>

#include "grinding_nova2s_driver/dashboard.hpp"

using namespace grinding_nova2s_driver;

TEST(Reply, ReadsTheVendorsExamples)
{
  std::string why;
  auto r = parse_reply("0,{1},MovL(pose={-500,100,200,150,0,90});", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_EQ(r->values, std::vector<std::string>{"1"});

  r = parse_reply("-10000,{},Mov(-500,100,200,150,0,90);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_EQ(r->error_id, -10000);
  EXPECT_TRUE(r->values.empty());

  r = parse_reply("0,{5},RobotMode();", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_EQ(r->values, std::vector<std::string>{"5"});
  EXPECT_TRUE(answers(*r, "RobotMode()"));
}

TEST(Reply, RefusesSomethingAfterTheEcho)
{
  std::string why;
  EXPECT_FALSE(parse_reply("0,{},Stop()garbage;", &why));
  EXPECT_FALSE(parse_reply("Connection refused, IP:Port has been occupied", &why));
  EXPECT_FALSE(parse_reply("x,{},Stop();", &why));
}

TEST(Reply, MatchesTheEchoNumericallyAndByName)
{
  const std::string sent =
    servoj_command({1.0, -2.5, 3.0, 0.0, 90.0, -0.0001}, 0.04, 50.0, 500.0);
  EXPECT_EQ(
    sent,
    "ServoJ(1.0000,-2.5000,3.0000,0.0000,90.0000,-0.0001,t=0.040,aheadtime=50.0,gain=500.0)");
  std::string why;
  auto r = parse_reply(
    "0,{7},ServoJ(1,-2.5,3,0,90,-0.0001,t=0.04,aheadtime=50,gain=500);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_TRUE(answers(*r, sent));
  EXPECT_EQ(queue_id_of(*r), 7u);

  auto other = parse_reply(
    "0,{7},ServoJ(1,-2.5,3,0,90.5,-0.0001,t=0.04,aheadtime=50,gain=500);", &why);
  ASSERT_TRUE(other);
  EXPECT_FALSE(answers(*other, sent));
  auto renamed = parse_reply(
    "0,{7},ServoJ(1,-2.5,3,0,90,-0.0001,t=0.04,gain=50,aheadtime=500);", &why);
  ASSERT_TRUE(renamed);
  EXPECT_FALSE(answers(*renamed, sent));
  auto stop = parse_reply("0,{},Stop();", &why);
  ASSERT_TRUE(stop);
  EXPECT_FALSE(answers(*stop, sent));
}

TEST(Reply, NumbersTooLargeAreUnreadableNotAnException)
{
  std::string why;
  EXPECT_FALSE(parse_reply("99999999999999999999,{},Stop();", &why));
  auto r = parse_reply("0,{99999999999999999999999},ServoJ(1,2,3,4,5,6);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_FALSE(queue_id_of(*r));
  r = parse_reply("0,{-3},ServoJ(1,2,3,4,5,6);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_FALSE(queue_id_of(*r));
}

TEST(Reply, ExplainsTheTwoSentencesItKnows)
{
  EXPECT_NE(
    explain_refusal("Connection refused, IP:Port has been occupied\t").find("ONE client"),
    std::string::npos);
  EXPECT_NE(explain_refusal("Control Mode Is Not Tcp").find("RequestControl"), std::string::npos);
  EXPECT_NE(explain_refusal("occupied, maybe").find("no reading"), std::string::npos);
  EXPECT_NE(explain_error_id(-10000).find("V4.5.0"), std::string::npos);
}

TEST(Numbers, AreReadWithoutTheLocale)
{
  EXPECT_EQ(parse_number("1.5"), 1.5);
  EXPECT_EQ(parse_number("-0.25"), -0.25);
  EXPECT_FALSE(parse_number("1,5"));
  EXPECT_FALSE(parse_number("nan"));
  EXPECT_FALSE(parse_number(""));
}
