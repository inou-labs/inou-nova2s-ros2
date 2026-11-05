// Reads port 30004 on its own thread and keeps the latest whole packet.
//
// It sends nothing. A lost stream is not reconnected while the hardware is active: the
// packet simply gets old, and read() reports ERROR once it is older than stale_after_ms.
#ifndef GRINDING_NOVA2S_DRIVER__FEEDBACK_READER_HPP_
#define GRINDING_NOVA2S_DRIVER__FEEDBACK_READER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "grinding_nova2s_driver/feedback.hpp"
#include "grinding_nova2s_driver/tcp_socket.hpp"

namespace grinding_nova2s_driver
{

struct FeedbackSample
{
  Feedback feedback;
  std::chrono::steady_clock::time_point received_at;
};

class FeedbackReader
{
public:
  ~FeedbackReader();

  bool start(const std::string & host, std::uint16_t port, int connect_timeout_ms,
    std::string * why);
  void stop();

  // The newest packet, or nullopt if none has come yet.
  std::optional<FeedbackSample> latest() const;
  // Waits until a packet newer than `after` arrives, up to timeout_ms.
  std::optional<FeedbackSample> wait_newer(
    std::chrono::steady_clock::time_point after, int timeout_ms) const;

  bool connected() const {return connected_.load();}
  std::string last_problem() const;
  std::uint64_t packets() const {return packets_.load();}

private:
  void run();

  TcpSocket socket_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::atomic<std::uint64_t> packets_{0};
  mutable std::mutex mutex_;
  std::optional<FeedbackSample> latest_;
  std::string problem_;
};

}  // namespace grinding_nova2s_driver

#endif  // GRINDING_NOVA2S_DRIVER__FEEDBACK_READER_HPP_
