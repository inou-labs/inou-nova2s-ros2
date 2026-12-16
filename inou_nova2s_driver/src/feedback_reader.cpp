#include "inou_nova2s_driver/feedback_reader.hpp"

#include <algorithm>
#include <cmath>


namespace inou_nova2s_driver
{

FeedbackReader::~FeedbackReader() {stop();}

bool FeedbackReader::start(
  const std::string & host, std::uint16_t port, int connect_timeout_ms, std::string * why)
{
  stop();
  {
    // Nothing from a previous connection may answer for this one: a packet kept from before
    // would pass the RobotType check for whatever is on the end now (Codex, on #3).
    std::lock_guard<std::mutex> lock(mutex_);
    latest_.reset();
    problem_.clear();
  }
  if (!socket_.connect(host, port, connect_timeout_ms, why)) {return false;}
  connected_ = true;
  running_ = true;
  thread_ = std::thread([this] {run();});
  return true;
}

void FeedbackReader::stop()
{
  running_ = false;
  if (thread_.joinable()) {thread_.join();}
  socket_.close();
  connected_ = false;
}

std::optional<FeedbackSample> FeedbackReader::latest() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

std::optional<FeedbackSample> FeedbackReader::wait_newer(
  std::chrono::steady_clock::time_point after, int timeout_ms) const
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    auto sample = latest();
    if (sample && sample->received_at > after) {return sample;}
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return std::nullopt;
}

std::string FeedbackReader::last_problem() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return problem_;
}

void FeedbackReader::run()
{
  std::vector<std::uint8_t> buffer;
  buffer.reserve(4 * kFeedbackBytes);
  std::uint8_t chunk[4096];
  while (running_) {
    std::size_t n = 0;
    // Short, so stop() is never kept waiting; staleness is judged by the reader of latest().
    auto io = socket_.receive(chunk, sizeof(chunk), &n, 20);
    if (io == TcpSocket::Io::kTimedOut) {continue;}
    if (io != TcpSocket::Io::kOk) {
      std::lock_guard<std::mutex> lock(mutex_);
      problem_ = io == TcpSocket::Io::kClosed ?
        "the controller closed the feedback connection (30004)" :
        "reading the feedback connection (30004) failed";
      connected_ = false;
      return;
    }
    buffer.insert(buffer.end(), chunk, chunk + n);
    // DRAIN what is already waiting before believing anything. After this thread was late
    // (scheduling, a busy machine) the socket holds a backlog, and its oldest packets would
    // otherwise be stamped "now" and read as the arm's present state (Codex, on #3).
    while (true) {
      std::size_t more = 0;
      auto drained = socket_.receive(chunk, sizeof(chunk), &more, 0);
      if (drained != TcpSocket::Io::kOk) {break;}
      buffer.insert(buffer.end(), chunk, chunk + more);
    }
    // Keep only the newest whole packet; anything older is history.
    std::optional<Feedback> newest;
    std::string why;
    while (true) {
      auto start = find_feedback(buffer.data(), buffer.size());
      if (start < 0) {
        // Keep a tail that may be the beginning of a packet.
        if (buffer.size() > kFeedbackBytes) {
          buffer.erase(buffer.begin(), buffer.end() - static_cast<std::ptrdiff_t>(kFeedbackBytes));
        }
        break;
      }
      auto decoded = decode_feedback(buffer.data() + start, buffer.size() - start, &why);
      buffer.erase(
        buffer.begin(), buffer.begin() + start + static_cast<std::ptrdiff_t>(kFeedbackBytes));
      if (decoded) {
        newest = decoded;
        std::lock_guard<std::mutex> lock(mutex_);
        if (marking_) {
          bool moving = decoded->running_status != 0;
          for (double v : decoded->qd_actual_deg_s) {
            if (!(std::fabs(v) < mark_threshold_deg_s_)) {moving = true;}
          }
          since_mark_.moved = since_mark_.moved || moving;
          ++since_mark_.packets;
          since_mark_.last = *decoded;
        }
      } else {
        std::lock_guard<std::mutex> lock(mutex_);
        problem_ = why;
      }
    }
    if (newest) {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = std::chrono::steady_clock::now();
      latest_ = FeedbackSample{*newest, now};
      ++packets_;
      if (marking_) {
        since_mark_.last_at = now;
        since_mark_.longest_gap_ms = std::max(
          since_mark_.longest_gap_ms,
          std::chrono::duration<double, std::milli>(now - last_arrival_).count());
        last_arrival_ = now;
      }
    }
  }
}

void FeedbackReader::mark(double at_rest_below_deg_s)
{
  std::lock_guard<std::mutex> lock(mutex_);
  marking_ = true;
  mark_threshold_deg_s_ = at_rest_below_deg_s;
  last_arrival_ = std::chrono::steady_clock::now();
  since_mark_ = SinceMark{};
}

FeedbackReader::SinceMark FeedbackReader::since_mark() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  SinceMark out = since_mark_;
  out.longest_gap_ms = std::max(
    out.longest_gap_ms,
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - last_arrival_).count());
  return out;
}

}  // namespace inou_nova2s_driver
