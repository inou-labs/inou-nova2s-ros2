#include "nova2s_driver/nova2s_dashboard.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include "nova2s_driver/dashboard.hpp"

namespace nova2s_driver
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr std::uint64_t kDisabled = static_cast<std::uint64_t>(RobotMode::kDisabled);
constexpr std::uint64_t kEnabled = static_cast<std::uint64_t>(RobotMode::kEnable);
constexpr std::uint64_t kInError = static_cast<std::uint64_t>(RobotMode::kError);

bool whole(double v) {return std::isfinite(v) && std::floor(v) == v;}
constexpr double kLargestSeq = 9007199254740991.0;  // 2^53 - 1

// 0 unless `v` is exactly one of the request kinds; checked as a double, before any cast
// (a cast of 1e30 to int is undefined; Codex, on #2).
int kind_of(double v)
{
  if (!whole(v) || v < static_cast<double>(RequestKind::kEnable) ||
    v > static_cast<double>(RequestKind::kReadInput))
  {
    return 0;
  }
  return static_cast<int>(v);
}

bool in_alarm(const Feedback & f)
{
  return f.error_status != 0 || f.robot_mode == kInError;
}

std::string result_name(RequestResult r)
{
  switch (r) {
    case RequestResult::kNone: return "none";
    case RequestResult::kDone: return "done";
    case RequestResult::kBusy: return "busy";
    case RequestResult::kInvalid: return "invalid";
    case RequestResult::kArmServoing: return "the arm is servoing";
    case RequestResult::kPortUnusable: return "the command port is not usable";
    case RequestResult::kNoFeedback: return "no fresh feedback";
    case RequestResult::kWrongState: return "not from the state it changes";
    case RequestResult::kMoving: return "the arm is moving";
    case RequestResult::kAlarm: return "in an alarm";
    case RequestResult::kControllerRefused: return "refused by the controller";
    case RequestResult::kNoAnswer: return "no answer: it may or may not have run";
    case RequestResult::kNotReached: return "taken, but the mode was not seen";
    case RequestResult::kStillInAlarm: return "still in an alarm";
    case RequestResult::kMovedAfterClear: return "the arm moved after ClearError(); Stop() was tried, whether it was sent and the arm stopped is unknown";
    case RequestResult::kReadbackDiffers: return "the output read back differs";
    case RequestResult::kCancelled: return "cancelled by a deactivation before it started";
  }
  return "?";
}
}  // namespace

Nova2sDashboard::~Nova2sDashboard()
{
  end_worker();
  feedback_.stop();
  link_.reset();
}

CallbackReturn Nova2sDashboard::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("Nova2sDashboard." + info.name);
  std::string why;
  auto parsed = parse_dashboard_config(info, &why);
  if (!parsed) {
    RCLCPP_FATAL(logger_, "Refusing to load: %s", why.c_str());
    return CallbackReturn::ERROR;
  }
  config_ = *parsed;
  robot_mode_ = enable_status_ = running_status_ = error_status_ = kNan;
  collision_state_ = safety_state_ = feedback_age_ms_ = kNan;
  value_state_ = kNan;
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Nova2sDashboard::export_state_interfaces()
{
  const std::string & g = info_.name;
  std::vector<hardware_interface::StateInterface> out;
  out.emplace_back(g, "robot_mode", &robot_mode_);
  out.emplace_back(g, "enable_status", &enable_status_);
  out.emplace_back(g, "running_status", &running_status_);
  out.emplace_back(g, "error_status", &error_status_);
  out.emplace_back(g, "collision_state", &collision_state_);
  out.emplace_back(g, "safety_state", &safety_state_);
  out.emplace_back(g, "feedback_age_ms", &feedback_age_ms_);
  out.emplace_back(g, "request_done", &done_state_);
  out.emplace_back(g, "request_result", &result_state_);
  out.emplace_back(g, "request_value", &value_state_);
  out.emplace_back(g, "request_error_id", &error_id_state_);
  out.emplace_back(g, "request_busy", &busy_state_);
  return out;
}

std::vector<hardware_interface::CommandInterface> Nova2sDashboard::export_command_interfaces()
{
  const std::string & g = info_.name;
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(g, "request_seq", &seq_command_);
  out.emplace_back(g, "request_kind", &kind_command_);
  out.emplace_back(g, "request_terminal", &terminal_command_);
  out.emplace_back(g, "request_value", &value_command_);
  return out;
}

CallbackReturn Nova2sDashboard::on_configure(const rclcpp_lifecycle::State &)
{
  std::string why;
  if (!feedback_.start(
      config_.robot_ip, config_.feedback_port, config_.connect_timeout_ms, &why,
      config_.stale_after_ms))
  {
    RCLCPP_ERROR(logger_, "Feedback port %u: %s", config_.feedback_port, why.c_str());
    return CallbackReturn::FAILURE;
  }
  auto sample = feedback_.wait_newer(Clock::time_point{}, config_.connect_timeout_ms);
  if (!sample || sample->feedback.robot_type != kNova2sRobotType) {
    RCLCPP_ERROR(
      logger_, "%s", sample ?
      ("The controller says RobotType " + std::to_string(sample->feedback.robot_type) +
      "; a Nova 2s says 162. Not using it.").c_str() :
      ("No whole feedback packet within the connect timeout. " + feedback_.last_problem()).c_str());
    feedback_.stop();
    return CallbackReturn::FAILURE;
  }
  link_ = shared_link_for(config_.robot_ip, config_.dashboard_port);
  bool opened;
  {
    std::lock_guard<std::mutex> lock(link_->mutex);
    opened = open_shared_link(
      *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why);
  }
  if (!opened) {
    RCLCPP_ERROR(logger_, "Command port %u: %s", config_.dashboard_port, why.c_str());
    link_.reset();
    feedback_.stop();
    return CallbackReturn::FAILURE;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = true;
    pending_.reset();
    busy_ = false;
  }
  worker_ = std::thread([this] {worker_loop();});
  RCLCPP_INFO(
    logger_, "Dashboard of the Nova 2s at %s: %d outputs, %d inputs", config_.robot_ip.c_str(),
    config_.outputs, config_.inputs);
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_worker();
  feedback_.stop();
  link_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_activate(const rclcpp_lifecycle::State &)
{
  // Whatever the command interfaces hold now was not asked of this activation.
  // Only a number write() would have taken (Codex, on #2, round 6): one beyond 2^53 - 1 left
  // in the command interface would otherwise refuse every request after it.
  if (whole(seq_command_) && seq_command_ <= kLargestSeq) {
    last_seq_seen_ = std::max(last_seq_seen_, seq_command_);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  accepting_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Nothing taken from now on, nothing taken but not yet started will start, and what has
  // started is watched to its end before this returns (Codex, on #2).
  std::unique_lock<std::mutex> lock(mutex_);
  accepting_ = false;
  if (pending_) {
    // Said, so whoever waits for this number is answered (Codex, on #2).
    finished_seq_ = pending_->seq;
    finished_ = Outcome{RequestResult::kCancelled, kNan, 0};
    pending_.reset();
  }
  idle_.wait(lock, [this] {return !busy_;});
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_shutdown(const rclcpp_lifecycle::State &)
{
  end_worker();
  feedback_.stop();
  link_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_error(const rclcpp_lifecycle::State &)
{
  end_worker();
  feedback_.stop();
  link_.reset();
  return CallbackReturn::SUCCESS;
}

void Nova2sDashboard::end_worker()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
    accepting_ = false;
    pending_.reset();
  }
  wake_.notify_all();
  if (worker_.joinable()) {worker_.join();}
}

return_type Nova2sDashboard::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  auto sample = feedback_.latest();
  const double age_ms = sample ?
    std::chrono::duration<double, std::milli>(Clock::now() - sample->received_at).count() : kNan;
  if (sample && age_ms <= config_.stale_after_ms) {
    const Feedback & f = sample->feedback;
    robot_mode_ = static_cast<double>(f.robot_mode);
    enable_status_ = f.enable_status;
    running_status_ = f.running_status;
    error_status_ = f.error_status;
    collision_state_ = f.collision_state;
    safety_state_ = f.safety_state;
  } else {
    robot_mode_ = enable_status_ = running_status_ = error_status_ = kNan;
    collision_state_ = safety_state_ = kNan;
  }
  feedback_age_ms_ = age_ms;
  std::lock_guard<std::mutex> lock(mutex_);
  done_state_ = finished_seq_;
  result_state_ = static_cast<double>(finished_.result);
  value_state_ = finished_.value;
  error_id_state_ = finished_.error_id;
  busy_state_ = busy_seq_;
  return return_type::OK;
}

return_type Nova2sDashboard::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  const double seq = seq_command_;
  // Only numbers a double counts exactly: one beyond would leave no next (Codex, on #2).
  if (!whole(seq) || seq <= last_seq_seen_ || seq > kLargestSeq) {return return_type::OK;}
  last_seq_seen_ = seq;
  Request r{seq, kind_of(kind_command_), terminal_command_, value_command_};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!accepting_) {return return_type::OK;}
    if (busy_ || pending_) {
      // Not queued: a request that waits behind another would run on a state nobody judged.
      // Said apart from the results, so the one that runs is not hidden (Codex, on #2).
      busy_seq_ = seq;
      return return_type::OK;
    }
    pending_ = r;
  }
  wake_.notify_all();
  return return_type::OK;
}

void Nova2sDashboard::worker_loop()
{
  while (true) {
    Request request;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [this] {return !running_ || pending_.has_value();});
      if (!running_) {return;}
      request = *pending_;
      pending_.reset();
      busy_ = true;
    }
    Outcome outcome = run(request);
    RCLCPP_INFO(
      logger_, "Request %.0f (kind %d): %s", request.seq, request.kind,
      result_name(outcome.result).c_str());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      busy_ = false;
      finished_seq_ = request.seq;
      finished_ = outcome;
    }
    idle_.notify_all();
  }
}

bool Nova2sDashboard::at_rest(const Feedback & f) const
{
  if (f.running_status != 0) {return false;}
  for (double v : f.qd_actual_deg_s) {
    if (!(std::fabs(v) < config_.at_rest_below_deg_s)) {return false;}
  }
  return true;
}

std::optional<FeedbackSample> Nova2sDashboard::fresh_sample() const
{
  // A packet that arrived after this moment, so nothing judged is older than the request.
  return feedback_.wait_newer(Clock::now(), config_.stale_after_ms);
}

bool Nova2sDashboard::still_fresh(const FeedbackSample & sample) const
{
  // Looked at again just before the sentence goes out: a pause between judging and sending
  // must not let an old reading stand for now (Codex, on #2 to #4 together, round 11).
  return Clock::now() - sample.received_at <= std::chrono::milliseconds(config_.stale_after_ms);
}

Nova2sDashboard::Outcome Nova2sDashboard::run(const Request & request)
{
  if (request.kind == 0) {return {RequestResult::kInvalid, kNan, 0};}
  const auto kind = static_cast<RequestKind>(request.kind);
  // Held to the last reading: the arm cannot activate in the middle of a request.
  std::unique_lock<std::mutex> lock(link_->mutex);
  if (link_->servoing) {return {RequestResult::kArmServoing, kNan, 0};}
  // After a reply that never came the old connection is not used again: a new one carries no
  // late reply. Whether the sentence ran is told by the state read from 30004.
  std::string why;
  if (!open_shared_link(
      *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why))
  {
    RCLCPP_ERROR(logger_, "Command port %u: %s", config_.dashboard_port, why.c_str());
    return {RequestResult::kPortUnusable, kNan, 0};
  }
  Outcome out;
  switch (kind) {
    case RequestKind::kEnable:
    case RequestKind::kDisable:
      out = power(kind, lock);
      break;
    case RequestKind::kClearError:
      out = clear_error(lock);
      break;
    default:
      out = io(request, kind);
      break;
  }
  return out;
}

Nova2sDashboard::Outcome Nova2sDashboard::power(
  RequestKind kind, std::unique_lock<std::mutex> &)
{
  const bool enable = kind == RequestKind::kEnable;
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  const Feedback & f = s->feedback;
  if (in_alarm(f) || f.collision_state != 0) {return {RequestResult::kAlarm, kNan, 0};}
  if (f.robot_mode != (enable ? kDisabled : kEnabled)) {
    return {RequestResult::kWrongState, static_cast<double>(f.robot_mode), 0};
  }
  if (!at_rest(f)) {return {RequestResult::kMoving, kNan, 0};}

  const std::string sentence = enable ? "EnableRobot()" : "DisableRobot()";
  RCLCPP_WARN(logger_, "Sending %s, as asked", sentence.c_str());
  // Right before it goes out, after the log (Codex, on #2 to #4 together, round 12).
  if (!still_fresh(*s)) {return {RequestResult::kNoFeedback, kNan, 0};}
  auto r = link_->link.call(sentence, config_.power_timeout_ms);
  if (r.outcome != DashboardLink::Outcome::kAnswered) {
    RCLCPP_ERROR(
      logger_, "%s: %s; it may or may not have run", sentence.c_str(),
      outcome_name(r.outcome).c_str());
    return {RequestResult::kNoAnswer, kNan, 0};
  }
  if (r.reply.error_id != 0) {
    RCLCPP_ERROR(
      logger_, "%s refused: %s", sentence.c_str(), explain_error_id(r.reply.error_id).c_str());
    return {RequestResult::kControllerRefused, kNan, r.reply.error_id};
  }
  // Said by a packet that came after the reply, never by the reply.
  const std::uint64_t wanted = enable ? kEnabled : kDisabled;
  const auto deadline = Clock::now() + std::chrono::milliseconds(config_.power_timeout_ms);
  auto last = Clock::now();
  double seen = kNan;
  while (Clock::now() < deadline) {
    const int left_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now()).count());
    auto p = feedback_.wait_newer(last, std::max(1, std::min(left_ms, config_.stale_after_ms)));
    if (!p) {
      if (left_ms < config_.stale_after_ms) {break;}  // the window ended, not the stream
      return {RequestResult::kNoFeedback, seen, 0};
    }
    // Only what was seen within power_timeout_ms (Codex, on #2, round 4).
    if (p->received_at > deadline) {break;}
    last = p->received_at;
    seen = static_cast<double>(p->feedback.robot_mode);
    // The mode, and the rest of the same packet agreeing with it: enabled (or not) and no
    // alarm (Codex, on #2 to #4 together, round 10).
    const Feedback & f = p->feedback;
    const bool agrees = (f.enable_status != 0) == enable && f.error_status == 0 &&
      f.collision_state == 0;
    if (f.robot_mode == wanted && agrees) {return {RequestResult::kDone, seen, 0};}
  }
  // Said as a failure and nothing more (2026-12-16, user decision: minimal first; a lockout
  // until a person confirms is for later, design doc 4 (g)).
  return {RequestResult::kNotReached, seen, 0};
}

Nova2sDashboard::Watch Nova2sDashboard::watch_at_rest(
  Clock::time_point since, int window_ms, Clock::time_point answered_at,
  std::optional<Feedback> * last_seen)
{
  // Every packet since the mark (set before the sentence went out) counts, those that came
  // while the reply was awaited included (feedback_reader.hpp, SinceMark).
  const auto deadline = since + std::chrono::milliseconds(window_ms);
  auto stop_it = [&]() {
      // On a poisoned link Stop() is still the one sentence that goes out (dashboard_link.hpp).
      auto stop = link_->link.call("Stop()", config_.reply_timeout_ms);
      RCLCPP_ERROR(
        logger_, "The arm moved after ClearError(); Stop() %s. Look at the arm.",
        stop.outcome == DashboardLink::Outcome::kAnswered && stop.reply.error_id == 0 ?
        "was accepted" : "was NOT accepted");
      return Watch::kMovedAndStopTried;
    };
  // Only packets read within the window count, by when they were read (feedback_reader.hpp):
  // a look after the deadline sees the whole window and nothing past it (Codex, on #2,
  // rounds 6 to 8).
  feedback_.end_window_at(deadline);
  while (true) {
    const bool past = Clock::now() >= deadline;
    auto seen = feedback_.since_mark();
    // A motion already seen is stopped at once, whatever is still to be counted (Codex, on #2
    // and #3 together, round 5).
    if (seen.moved) {
      *last_seen = seen.last;
      return stop_it();
    }
    if (past && seen.counted_before < deadline) {
      // Something read within the window may not be counted yet (Codex, on #2, round 9):
      // wait for the reading thread to come round, or say it was not seen.
      if (Clock::now() < deadline + std::chrono::milliseconds(config_.stale_after_ms)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      *last_seen = seen.last;
      if (seen.moved) {return stop_it();}
      return Watch::kNotSeen;
    }
    *last_seen = seen.last;
    if (seen.moved) {return stop_it();}
    if (seen.longest_gap_ms > config_.stale_after_ms) {return Watch::kNotSeen;}
    if (past) {
      // Never from no packet, nor from packets that all came before the reply.
      // Nor from a packet counted after the deadline: the window was ended late (this thread
      // was held up) and what came after it is no part of the answer (Codex, on #2 and #3
      // together, round 3).
      return seen.packets > 0 && seen.last_at >= answered_at && seen.last_at <= deadline ?
             Watch::kStillAtRest : Watch::kNotSeen;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

Nova2sDashboard::Outcome Nova2sDashboard::clear_error(std::unique_lock<std::mutex> &)
{
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  if (!in_alarm(s->feedback)) {
    return {RequestResult::kWrongState, static_cast<double>(s->feedback.robot_mode), 0};
  }
  if (!at_rest(s->feedback)) {return {RequestResult::kMoving, kNan, 0};}

  RCLCPP_WARN(logger_, "Sending ClearError(), as asked. It does not enable the arm.");
  // Every packet from before the sentence goes out is watched, those that come while its reply
  // is awaited too: a queue the alarm held may run as soon as it is cleared, even a motion that
  // is over before the reply, and the reply may be late or lost (Codex, on #2). The reply is
  // awaited only reply_timeout_ms: the longest a motion can go on before Stop() can be sent
  // (one command port, one sentence at a time).
  feedback_.mark(config_.at_rest_below_deg_s);
  // Right before it goes out, after the log and the mark (Codex, on #2 to #4 together, round 12).
  if (!still_fresh(*s)) {return {RequestResult::kNoFeedback, kNan, 0};}
  const auto sent_at = Clock::now();
  auto r = link_->link.call("ClearError()", config_.reply_timeout_ms);
  if (r.outcome == DashboardLink::Outcome::kNotConnected) {
    return {RequestResult::kPortUnusable, kNan, 0};
  }
  std::optional<Feedback> seen;
  // The window runs power_timeout_ms past the reply, whenever the reply came.
  const auto answered_at = Clock::now();
  const int window_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
      answered_at - sent_at).count()) + config_.power_timeout_ms;
  const auto watched = watch_at_rest(sent_at, window_ms, answered_at, &seen);
  const double mode = seen ? static_cast<double>(seen->robot_mode) : kNan;
  if (watched == Watch::kMovedAndStopTried) {
    return {RequestResult::kMovedAfterClear, mode, 0};
  }
  if (watched == Watch::kNotSeen || !seen) {
    // Unwatched after a clear, answered or not: whatever it released may be moving now.
    // Stopped, once, and said as unknown (Codex, on #2, rounds 3 and 4).
    auto stop = link_->link.call("Stop()", config_.reply_timeout_ms);
    RCLCPP_ERROR(
      logger_, "30004 went quiet after ClearError() (%s); Stop() %s. Look at the arm.",
      outcome_name(r.outcome).c_str(),
      stop.outcome == DashboardLink::Outcome::kAnswered && stop.reply.error_id == 0 ?
      "was accepted" : "was NOT accepted");
    return {r.outcome == DashboardLink::Outcome::kAnswered ?
      RequestResult::kNoFeedback : RequestResult::kNoAnswer, mode, 0};
  }
  if (r.outcome != DashboardLink::Outcome::kAnswered) {
    RCLCPP_ERROR(logger_, "ClearError(): %s", outcome_name(r.outcome).c_str());
    return {RequestResult::kNoAnswer, mode, 0};
  }
  if (r.reply.error_id != 0) {
    return {RequestResult::kControllerRefused, mode, r.reply.error_id};
  }
  // Taken and the alarm still there: said as a failure (2026-12-16, user decision, as above).
  if (in_alarm(*seen)) {return {RequestResult::kStillInAlarm, mode, 0};}
  return {RequestResult::kDone, mode, 0};
}

Nova2sDashboard::Outcome Nova2sDashboard::io(const Request & request, RequestKind kind)
{
  const int count = kind == RequestKind::kReadInput ? config_.inputs : config_.outputs;
  if (!whole(request.terminal) || request.terminal < 1 || request.terminal > count) {
    return {RequestResult::kInvalid, kNan, 0};
  }
  const int t = static_cast<int>(request.terminal);
  auto read_level = [&](const std::string & sentence, Outcome * failed) -> std::optional<int> {
      auto r = link_->link.call(sentence, config_.reply_timeout_ms);
      if (r.outcome != DashboardLink::Outcome::kAnswered) {
        *failed = {RequestResult::kNoAnswer, kNan, 0};
        return std::nullopt;
      }
      if (r.reply.error_id != 0) {
        *failed = {RequestResult::kControllerRefused, kNan, r.reply.error_id};
        return std::nullopt;
      }
      auto v = r.reply.values.size() == 1 ? parse_number(r.reply.values[0]) : std::nullopt;
      if (!v || (*v != 0.0 && *v != 1.0)) {
        RCLCPP_ERROR(logger_, "%s: an answer that is not 0 or 1: \"%s\"", sentence.c_str(),
          r.said.c_str());
        *failed = {RequestResult::kNoAnswer, kNan, 0};
        return std::nullopt;
      }
      return static_cast<int>(*v);
    };
  Outcome failed;
  if (kind == RequestKind::kReadInput || kind == RequestKind::kReadOutput) {
    auto v = read_level(
      (kind == RequestKind::kReadInput ? "DI(" : "GetDO(") + std::to_string(t) + ")", &failed);
    if (!v) {return failed;}
    return {RequestResult::kDone, static_cast<double>(*v), 0};
  }
  // set_output: only while the arm is at rest (a signal changed mid-motion is a step nobody
  // planned), then read back.
  if (request.value != 0.0 && request.value != 1.0) {return {RequestResult::kInvalid, kNan, 0};}
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  if (!at_rest(s->feedback)) {return {RequestResult::kMoving, kNan, 0};}
  if (!still_fresh(*s)) {return {RequestResult::kNoFeedback, kNan, 0};}
  const int level = static_cast<int>(request.value);
  const std::string sentence =
    "DOInstant(" + std::to_string(t) + "," + std::to_string(level) + ")";
  auto r = link_->link.call(sentence, config_.reply_timeout_ms);
  if (r.outcome != DashboardLink::Outcome::kAnswered) {return {RequestResult::kNoAnswer, kNan, 0};}
  if (r.reply.error_id != 0) {
    return {RequestResult::kControllerRefused, kNan, r.reply.error_id};
  }
  auto v = read_level("GetDO(" + std::to_string(t) + ")", &failed);
  if (!v) {return failed;}
  if (*v != level) {return {RequestResult::kReadbackDiffers, static_cast<double>(*v), 0};}
  return {RequestResult::kDone, static_cast<double>(*v), 0};
}

}  // namespace nova2s_driver

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nova2s_driver::Nova2sDashboard, hardware_interface::SystemInterface)
