// The Nova 2s's dashboard under ros2_control: power, alarm, digital IO and the safety state,
// as GPIO interfaces of their own hardware component.
//
// Why a component of its own: ros2_control offers no command interface of an INACTIVE
// hardware, and power is turned on while the arm (Nova2sSystem) is inactive: enable, then
// activate, then move. So the dashboard is a second component, kept active, on the SAME
// connection to 29999 as the arm (shared_link.hpp; the controller takes one client).
// UR's driver keeps the same split, with its dashboard client on a port of its own.
//
// A request is a handshake on the GPIO named after this component:
//
//   command  request_seq       a new whole number (greater than the last) starts a request
//            request_kind      RequestKind
//            request_terminal  for IO: the terminal, 1-based
//            request_value     for set_output: 0 or 1
//   state    request_done      the request_seq of the last request that finished (or was
//                              cancelled by a deactivation before it started)
//            request_busy      the request_seq of the last request refused because another
//                              had not finished (kept apart, so neither hides the other)
//            request_result    RequestResult of that request
//            request_value     what it read: the RobotMode seen after a power request, the
//                              level of an input or an output
//            request_error_id  the controller's ErrorID when it refused (kControllerRefused)
//   state    robot_mode, enable_status, running_status, error_status, collision_state,
//            safety_state (the 30004 byte as it came, active-low bits), feedback_age_ms.
//            NaN while no packet is fresher than stale_after_ms.
//
// The requests run on this component's own thread, never in read() or write(), and each holds
// the shared link's mutex from its first check to its last reading. Nothing is sent while the
// arm is servoing. EnableRobot(), DisableRobot() and ClearError() are sent ONLY here, ONLY when
// asked; RequestControl() is never sent by anything. Nothing is ever re-sent.
#ifndef INOU_NOVA2S_DRIVER__NOVA2S_DASHBOARD_HPP_
#define INOU_NOVA2S_DRIVER__NOVA2S_DASHBOARD_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "inou_nova2s_driver/feedback_reader.hpp"
#include "inou_nova2s_driver/shared_link.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace inou_nova2s_driver
{

enum class RequestKind : int
{
  kEnable = 1,        // EnableRobot(), from DISABLED only
  kDisable = 2,       // DisableRobot(), from ENABLE only, at rest
  kClearError = 3,    // ClearError(), in an alarm only, at rest
  kSetOutput = 4,     // DOInstant(t,v), at rest, then GetDO(t) read back
  kReadOutput = 5,    // GetDO(t)
  kReadInput = 6,     // DI(t)
};

enum class RequestResult : int
{
  kNone = 0,
  kDone = 1,
  kBusy = 2,               // another request had not finished; this one was not started
  kInvalid = 3,            // an unknown kind, a terminal outside the cell's, a value not 0/1
  kArmServoing = 4,        // the arm component owns the port (it is active)
  kPortUnusable = 5,       // 29999 could not be opened, or is out of step after a lost reply
  kNoFeedback = 6,         // no packet fresher than stale_after_ms
  kWrongState = 7,         // enable not from DISABLED, disable not from ENABLE, clear with no alarm
  kMoving = 8,             // the arm is not at rest
  kAlarm = 9,              // enable / disable in an alarm: clear it first
  kControllerRefused = 10, // answered with a non-zero ErrorID (request_error_id)
  kNoAnswer = 11,          // no reply in time: it may or may not have run. The port is out of
                           // step until the hardware is configured again.
  kNotReached = 12,        // taken, but the mode asked for was not seen within power_timeout_ms
  kStillInAlarm = 13,      // ClearError() taken, the alarm is still there
  kMovedAfterClear = 14,   // the arm moved after ClearError(); Stop() was sent; state unknown
  kReadbackDiffers = 15,   // the output read back is not what was set
  kCancelled = 16,         // taken, then the dashboard was deactivated before it started
};

struct DashboardConfig
{
  std::string robot_ip;
  std::uint16_t dashboard_port = 29999;
  std::uint16_t feedback_port = 30004;
  int connect_timeout_ms = 0;
  int reply_timeout_ms = 0;     // IO and Stop()
  int power_timeout_ms = 0;     // the reply to a power / alarm sentence, and the watch after it
  int stale_after_ms = 0;
  double at_rest_below_deg_s = 0.0;
  int outputs = 0;              // the controller's digital output terminals (no default)
  int inputs = 0;
};

std::optional<DashboardConfig> parse_dashboard_config(
  const hardware_interface::HardwareInfo & info, std::string * why);

class Nova2sDashboard : public hardware_interface::SystemInterface
{
public:
  ~Nova2sDashboard() override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Request
  {
    double seq = 0.0;
    int kind = 0;
    double terminal = 0.0;
    double value = 0.0;
  };
  struct Outcome
  {
    RequestResult result = RequestResult::kNone;
    double value = std::numeric_limits<double>::quiet_NaN();
    int error_id = 0;
  };

  void worker_loop();
  Outcome run(const Request & request);
  Outcome power(RequestKind kind, std::unique_lock<std::mutex> & lock);
  Outcome clear_error(std::unique_lock<std::mutex> & lock);
  // With the link's mutex held: marks the port out of step and passes `outcome` on.
  Outcome unconfirmed(Outcome outcome);
  // Watches 30004 from `since` for `window_ms`, stopping the arm at the first motion. Every
  // gap longer than stale_after_ms ends it as not seen.
  enum class Watch { kStillAtRest, kMovedAndStopSent, kNotSeen };
  Watch watch_at_rest(std::chrono::steady_clock::time_point since, int window_ms,
    std::chrono::steady_clock::time_point answered_at, std::optional<Feedback> * last_seen);
  Outcome io(const Request & request, RequestKind kind);
  bool at_rest(const Feedback & f) const;
  std::optional<FeedbackSample> fresh_sample() const;
  void end_worker();

  rclcpp::Logger logger_ = rclcpp::get_logger("Nova2sDashboard");
  DashboardConfig config_;
  FeedbackReader feedback_;
  std::shared_ptr<SharedLink> link_;

  // Interfaces (doubles, as ros2_control has them).
  double robot_mode_ = 0, enable_status_ = 0, running_status_ = 0, error_status_ = 0,
    collision_state_ = 0, safety_state_ = 0, feedback_age_ms_ = 0;
  double done_state_ = 0, result_state_ = 0, value_state_ = 0, error_id_state_ = 0,
    busy_state_ = 0;
  double seq_command_ = 0, kind_command_ = 0, terminal_command_ = 0, value_command_ = 0;

  double last_seq_seen_ = 0.0;  // write() only

  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool running_ = false;            // mutex_
  std::optional<Request> pending_;  // mutex_: the request the worker is to run or runs
  bool busy_ = false;               // mutex_
  bool accepting_ = false;          // mutex_: active; on_deactivate closes it
  std::condition_variable idle_;    // busy_ went false
  double busy_seq_ = 0.0;           // mutex_
  double finished_seq_ = 0.0;       // mutex_
  Outcome finished_;                // mutex_
};

}  // namespace inou_nova2s_driver

#endif  // INOU_NOVA2S_DRIVER__NOVA2S_DASHBOARD_HPP_
