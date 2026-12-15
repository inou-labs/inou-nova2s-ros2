// Nova2sDashboard against the fake controller: power, alarm and IO requests, and the one
// command port shared with the arm (Nova2sSystem).
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <tuple>

#include "description.hpp"
#include "fake_nova2s.hpp"
#include "hardware_interface/component_parser.hpp"
#include "inou_nova2s_driver/nova2s_dashboard.hpp"
#include "inou_nova2s_driver/nova2s_system.hpp"

using namespace inou_nova2s_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
ParamMap dashboard_params(int dashboard_port, int feedback_port)
{
  return {
    {"robot_ip", "127.0.0.1"},
    {"dashboard_port", std::to_string(dashboard_port)},
    {"feedback_port", std::to_string(feedback_port)},
    {"connect_timeout_ms", "2000"},
    {"reply_timeout_ms", "200"},
    {"power_timeout_ms", "400"},
    {"stale_after_ms", "50"},
    {"at_rest_below_deg_s", "0.5"},
    {"outputs", "8"},
    {"inputs", "8"},
  };
}

hardware_interface::HardwareInfo dashboard_description(const ParamMap & hardware)
{
  std::string urdf =
    "<?xml version=\"1.0\"?><robot name=\"nova2s\"><link name=\"base_link\"/>"
    "<ros2_control name=\"nova2s_dashboard\" type=\"system\"><hardware>"
    "<plugin>inou_nova2s_driver/Nova2sDashboard</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware></ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

struct Answer
{
  RequestResult result;
  double value;
  double error_id;
};

class DashboardTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dashboard = std::make_unique<Nova2sDashboard>();
    ASSERT_EQ(
      dashboard->on_init(dashboard_description(
        dashboard_params(fake.dashboard_port(), fake.feedback_port()))),
      CallbackReturn::SUCCESS);
    states = dashboard->export_state_interfaces();
    commands = dashboard->export_command_interfaces();
  }

  void TearDown() override
  {
    arm.reset();
    dashboard.reset();
    // Never, by any path.
    EXPECT_EQ(fake.count("RequestControl"), 0u);
  }

  bool bring_up()
  {
    return dashboard->on_configure(state) == CallbackReturn::SUCCESS &&
           dashboard->on_activate(state) == CallbackReturn::SUCCESS;
  }

  double state_of(const std::string & name)
  {
    for (auto & s : states) {
      if (s.get_interface_name() == name) {return s.get_value();}
    }
    return NAN;
  }

  void command(const std::string & name, double v)
  {
    for (auto & c : commands) {
      if (c.get_interface_name() == name) {(void)c.set_value(v);}
    }
  }

  // Writes the request as a controller would, then runs the loop until it is answered.
  void send(RequestKind kind, int terminal = 0, double value = 0.0)
  {
    ++seq;
    command("request_kind", static_cast<double>(kind));
    command("request_terminal", terminal);
    command("request_value", value);
    command("request_seq", seq);
    cycle();
  }

  void cycle()
  {
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    dashboard->read(time, period);
    dashboard->write(time, period);
  }

  Answer wait_for(double which)
  {
    const auto until = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < until) {
      cycle();
      if (state_of("request_done") == which) {
        return {static_cast<RequestResult>(static_cast<int>(state_of("request_result"))),
          state_of("request_value"), state_of("request_error_id")};
      }
      std::this_thread::sleep_for(8ms);
    }
    ADD_FAILURE() << "request " << which << " was not answered";
    return {RequestResult::kNone, NAN, NAN};
  }

  Answer ask(RequestKind kind, int terminal = 0, double value = 0.0)
  {
    send(kind, terminal, value);
    return wait_for(seq);
  }

  std::unique_ptr<Nova2sSystem> make_arm()
  {
    auto a = std::make_unique<Nova2sSystem>();
    EXPECT_EQ(
      a->on_init(description(commanding_params(fake.dashboard_port(), fake.feedback_port()))),
      CallbackReturn::SUCCESS);
    return a;
  }

  FakeNova2s fake;
  std::unique_ptr<Nova2sDashboard> dashboard;
  std::unique_ptr<Nova2sSystem> arm;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State state;
  double seq = 0.0;
};
}  // namespace

TEST_F(DashboardTest, SendsNothingOnTheWayUp)
{
  ASSERT_TRUE(bring_up());
  for (int i = 0; i < 20; ++i) {cycle(); std::this_thread::sleep_for(8ms);}
  for (const char * never : {"EnableRobot", "DisableRobot", "ClearError", "DOInstant"}) {
    EXPECT_EQ(fake.count(never), 0u) << never;
  }
}

TEST_F(DashboardTest, PublishesTheSafetyStateAsItCame)
{
  fake.knobs.safety_state = 0xfd;  // bit 1 low: a protective stop
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(50ms);
  cycle();
  EXPECT_EQ(state_of("safety_state"), 253.0);
  EXPECT_EQ(state_of("robot_mode"), 5.0);
  EXPECT_LT(state_of("feedback_age_ms"), 50.0);
}

TEST_F(DashboardTest, AStaleStreamReadsAsNothing)
{
  ASSERT_TRUE(bring_up());
  fake.knobs.feedback_paused = true;
  std::this_thread::sleep_for(120ms);
  cycle();
  EXPECT_TRUE(std::isnan(state_of("robot_mode")));
  EXPECT_TRUE(std::isnan(state_of("safety_state")));
}

TEST_F(DashboardTest, EnablesADisabledArmAndSaysSoFromThePacket)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 5.0);
  EXPECT_EQ(fake.count("EnableRobot"), 1u);
}

TEST_F(DashboardTest, EnablesOnlyFromDisabled)
{
  ASSERT_TRUE(bring_up());  // the fake starts enabled
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kWrongState);
  EXPECT_EQ(fake.count("EnableRobot"), 0u);
}

TEST_F(DashboardTest, DisablesAnArmAtRest)
{
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kDisable);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 4.0);
}

TEST_F(DashboardTest, DoesNotDisableAMovingArm)
{
  ASSERT_TRUE(bring_up());
  fake.move_by_itself({10, 0, 0, 0, 0, 0}, 2.0);
  std::this_thread::sleep_for(50ms);
  auto a = ask(RequestKind::kDisable);
  EXPECT_EQ(a.result, RequestResult::kWrongState);  // RUNNING is not ENABLE
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
}

TEST_F(DashboardTest, DoesNotEnableInAnAlarm)
{
  fake.set_enabled(false);
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kEnable).result, RequestResult::kAlarm);
  EXPECT_EQ(fake.count("EnableRobot"), 0u);
}

TEST_F(DashboardTest, ARefusalCarriesTheErrorId)
{
  fake.set_enabled(false);
  fake.knobs.power_error_id = -1;
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kControllerRefused);
  EXPECT_EQ(a.error_id, -1.0);
}

TEST_F(DashboardTest, TakenButNotSeenIsNotDone)
{
  fake.set_enabled(false);
  fake.knobs.mode_change_delay_ms = 2000;  // longer than power_timeout_ms
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kNotReached);
  EXPECT_EQ(a.value, 4.0);
  // It may still happen: nothing more until configured again, the arm's activation neither
  // (Codex, on #2, round 3).
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  arm = make_arm();
  for (int i = 0; i < 300 && fake.robot_mode() != 5; ++i) {  // the enable comes through
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(fake.robot_mode(), 5u);
  std::this_thread::sleep_for(50ms);  // and is in a packet
  EXPECT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);  // a person configures again
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, NoAnswerLeavesThePortOutOfStepAndNothingIsResent)
{
  fake.set_enabled(false);
  fake.knobs.swallow_power = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kEnable).result, RequestResult::kNoAnswer);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  EXPECT_EQ(fake.count("EnableRobot"), 1u);
  EXPECT_EQ(fake.count("DI"), 0u);
}

TEST_F(DashboardTest, ClearsAnAlarmAndDoesNotEnable)
{
  fake.raise_alarm();
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kClearError);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 4.0);
  EXPECT_EQ(fake.count("EnableRobot"), 0u);
}

TEST_F(DashboardTest, ClearsOnlyInAnAlarm)
{
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kWrongState);
  EXPECT_EQ(fake.count("ClearError"), 0u);
}

TEST_F(DashboardTest, SaysWhenTheAlarmStays)
{
  fake.raise_alarm();
  fake.knobs.clear_leaves_alarm = true;
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kClearError);
  EXPECT_EQ(a.result, RequestResult::kStillInAlarm);
  EXPECT_EQ(a.value, 9.0);
}

TEST_F(DashboardTest, StopsAnArmThatMovesAfterTheClear)
{
  fake.raise_alarm();
  fake.knobs.clear_starts_motion = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kMovedAfterClear);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(fake.running());
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
}

TEST_F(DashboardTest, WatchesFromTheSendingEvenWhenTheClearIsNotAnswered)
{
  // A queue the alarm held runs once cleared, and the reply is lost (Codex, on #2).
  fake.raise_alarm();
  fake.knobs.clear_starts_motion = true;
  fake.knobs.swallow_clear = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kMovedAfterClear);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(fake.running());
}

TEST_F(DashboardTest, SeesAMotionThatIsOverBeforeTheClearIsAnswered)
{
  // Starts and ends while the reply is awaited (Codex, on #2, round 2).
  fake.raise_alarm();
  fake.knobs.clear_starts_motion = true;
  fake.knobs.clear_motion_ms = 40;
  fake.knobs.clear_reply_delay_ms = 150;  // reply_timeout_ms is 200
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kMovedAfterClear);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(DashboardTest, AFailedProbeOnConfiguringLeavesThePortOutOfStep)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);  // out of step
  fake.knobs.not_tcp_mode = true;
  EXPECT_EQ(arm->on_configure(state), CallbackReturn::FAILURE);  // RobotMode() refused
  fake.knobs.not_tcp_mode = false;
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  EXPECT_EQ(fake.count("DI"), 0u);
}

TEST_F(DashboardTest, StopsWhenTheClearIsNotAnsweredAndTheStreamFallsSilent)
{
  // Both lost (Codex, on #2, round 4).
  fake.raise_alarm();
  fake.knobs.swallow_clear = true;
  fake.knobs.silence_after_clear_ms = 0;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoAnswer);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(DashboardTest, AnAlarmThatStaysLeavesThePortOutOfStep)
{
  // It may clear later, after the watch (Codex, on #2, round 4).
  fake.raise_alarm();
  fake.knobs.clear_leaves_alarm = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kStillInAlarm);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
}

TEST_F(DashboardTest, AClearNotAnsweredIsNotDone)
{
  fake.raise_alarm();
  fake.knobs.swallow_clear = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoAnswer);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
}

TEST_F(DashboardTest, AStreamThatFallsSilentAfterTheClearIsNotDone)
{
  // One good packet, then nothing: not "done" from that one packet (Codex, on #2).
  fake.raise_alarm();
  fake.knobs.silence_after_clear_ms = 30;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoFeedback);
  // Unwatched after a clear: stopped once, and out of step (Codex, on #2, round 3).
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
}

TEST_F(DashboardTest, ABusyRefusalDoesNotHideTheResultOfTheOneThatRuns)
{
  fake.set_enabled(false);
  fake.knobs.mode_change_delay_ms = 200;
  ASSERT_TRUE(bring_up());
  send(RequestKind::kEnable);
  const double first = seq;
  std::this_thread::sleep_for(30ms);
  send(RequestKind::kReadInput, 1);
  const double second = seq;
  EXPECT_EQ(wait_for(first).result, RequestResult::kDone);
  EXPECT_EQ(state_of("request_busy"), second);
  EXPECT_EQ(fake.count("DI"), 0u);  // refused, not queued
}

TEST_F(DashboardTest, AKindFarOutOfRangeIsInvalidNotUndefined)
{
  ASSERT_TRUE(bring_up());
  ++seq;
  command("request_kind", 1e30);
  command("request_seq", seq);
  cycle();
  EXPECT_EQ(wait_for(seq).result, RequestResult::kInvalid);
}

TEST_F(DashboardTest, DeactivatingTakesNothingMoreAndWaitsForWhatRuns)
{
  fake.set_enabled(false);
  fake.knobs.mode_change_delay_ms = 200;
  ASSERT_TRUE(bring_up());
  send(RequestKind::kEnable);
  std::this_thread::sleep_for(30ms);
  ASSERT_EQ(dashboard->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.q_deg()[0], 0.0);
  cycle();
  EXPECT_EQ(state_of("request_done"), seq);  // finished before deactivation returned
  send(RequestKind::kDisable);              // written to an inactive dashboard
  std::this_thread::sleep_for(100ms);
  cycle();
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
}

TEST_F(DashboardTest, AfterTheArmsErrorTheDashboardDoesNotReopenThePortByItself)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);  // closes the shared port
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  EXPECT_EQ(fake.count("DI"), 0u);
  // A person configures the dashboard again: a new connection.
  ASSERT_EQ(dashboard->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_cleanup(state), CallbackReturn::SUCCESS);
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, SetsAnOutputAndReadsItBack)
{
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kSetOutput, 3, 1.0);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 1.0);
  EXPECT_TRUE(fake.output(3));
  EXPECT_EQ(ask(RequestKind::kReadOutput, 3).value, 1.0);
}

TEST_F(DashboardTest, AReadBackThatDiffersIsSaid)
{
  fake.knobs.do_readback_wrong = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kSetOutput, 3, 1.0).result, RequestResult::kReadbackDiffers);
}

TEST_F(DashboardTest, RefusesATerminalTheCellDoesNotHaveAndSendsNothing)
{
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kSetOutput, 9, 1.0).result, RequestResult::kInvalid);
  EXPECT_EQ(ask(RequestKind::kSetOutput, 2, 0.5).result, RequestResult::kInvalid);
  EXPECT_EQ(ask(RequestKind::kReadInput, 0).result, RequestResult::kInvalid);
  EXPECT_EQ(ask(static_cast<RequestKind>(42)).result, RequestResult::kInvalid);
  EXPECT_EQ(fake.count("DOInstant"), 0u);
  EXPECT_EQ(fake.count("DI"), 0u);
}

TEST_F(DashboardTest, DoesNotSetAnOutputWhileTheArmMoves)
{
  ASSERT_TRUE(bring_up());
  fake.move_by_itself({10, 0, 0, 0, 0, 0}, 2.0);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(ask(RequestKind::kSetOutput, 3, 1.0).result, RequestResult::kMoving);
  EXPECT_EQ(fake.count("DOInstant"), 0u);
}

TEST_F(DashboardTest, ReadsAnInput)
{
  fake.set_input(2, true);
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kReadInput, 2).value, 1.0);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).value, 0.0);
}

TEST_F(DashboardTest, SharesTheOneCommandPortWithTheArmAndSendsNothingWhileItServos)
{
  // The fake, like the controller, refuses a second client: both being configured at all
  // means they share one connection.
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kDisable).result, RequestResult::kArmServoing);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
  EXPECT_EQ(fake.count("DI"), 0u);

  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, EnableThenActivateIsTheOrder)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::FAILURE);  // disabled
  EXPECT_EQ(ask(RequestKind::kEnable).result, RequestResult::kDone);
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, TheArmComponentAloneStillSendsNoneOfAPersonsActs)
{
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_cleanup(state), CallbackReturn::SUCCESS);
  for (const char * never : {"EnableRobot", "DisableRobot", "ClearError"}) {
    EXPECT_EQ(fake.count(never), 0u) << never;
  }
}

TEST_F(DashboardTest, OnlyTheArmThatServosMaySayItStopped)
{
  // Two arm components on one controller (Codex, on #2, round 3).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  auto other = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(other->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(other->on_activate(state), CallbackReturn::FAILURE);
  ASSERT_EQ(other->on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kDisable).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, AnArmStopNotConfirmedKeepsThePortFromTheDashboard)
{
  // What was queued may still run after the arm lets go (Codex, on #2, round 5).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  auto arm_states = arm->export_state_interfaces();
  auto arm_commands = arm->export_command_interfaces();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  const auto began = std::chrono::steady_clock::now();
  for (auto next = began; std::chrono::steady_clock::now() - began < 150ms; ) {
    ASSERT_EQ(arm->read(time, period), return_type::OK);
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    (void)arm_commands[0].set_value(std::min(5.0, 20.0 * t) * M_PI / 180.0);
    ASSERT_EQ(arm->write(time, period), return_type::OK);
    next += 8ms;
    std::this_thread::sleep_until(next);
  }
  fake.knobs.stop_error_id = -1;
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(300ms);  // at rest anyway
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  EXPECT_EQ(fake.count("DI"), 0u);
}

TEST_F(DashboardTest, AClearIsNotDoneFromPacketsThatCameBeforeTheReply)
{
  // The stream falls silent just before the reply (Codex, on #2, round 5).
  fake.raise_alarm();
  fake.knobs.clear_reply_delay_ms = 100;
  fake.knobs.silence_after_clear_ms = 60;  // stale_after_ms is 50: only the window would end it
  ASSERT_TRUE(bring_up());
  EXPECT_NE(ask(RequestKind::kClearError).result, RequestResult::kDone);
}

TEST_F(DashboardTest, ASeqBeyondWhatADoubleCountsIsIgnored)
{
  ASSERT_TRUE(bring_up());
  command("request_kind", static_cast<double>(RequestKind::kReadInput));
  command("request_terminal", 1);
  command("request_seq", 1e30);
  cycle();
  std::this_thread::sleep_for(50ms);
  cycle();
  EXPECT_EQ(fake.count("DI"), 0u);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);  // still counts on
  // And across a deactivation with it still in the command interface (round 6).
  command("request_seq", 1e30);
  ASSERT_EQ(dashboard->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST(DashboardConfig, HasNoDefaultForTheTerminalCounts)
{
  auto params = dashboard_params(29999, 30004);
  params.erase("outputs");
  std::string why;
  EXPECT_FALSE(parse_dashboard_config(dashboard_description(params), &why));
  EXPECT_NE(why.find("outputs"), std::string::npos) << why;
}
