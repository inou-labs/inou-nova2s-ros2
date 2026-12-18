// The one connection to the command port (29999): one sentence out, one reply back.
//
// A call that is not answered in time leaves the link POISONED: its reply may still come,
// and the protocol has no id to tell it from the next one. A poisoned link is only ever used
// for Stop(), and frames that answer the unanswered commands are skipped while waiting.
// Nothing is ever re-sent.
#ifndef NOVA2S_DRIVER__DASHBOARD_LINK_HPP_
#define NOVA2S_DRIVER__DASHBOARD_LINK_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nova2s_driver/dashboard.hpp"
#include "nova2s_driver/tcp_socket.hpp"

namespace nova2s_driver
{

class DashboardLink
{
public:
  enum class Outcome
  {
    kAnswered,     // `reply` answers the command (its ErrorID may still be a refusal)
    kTimedOut,     // nothing that answers it within the time: it may or may not have run
    kClosed,       // the controller closed the connection; `said` is what it sent first
    kUnreadable,   // something came that is not a reply to this command
    kNotConnected,
  };

  struct Result
  {
    Outcome outcome = Outcome::kNotConnected;
    Reply reply;
    std::string said;  // the raw text, for the log
    double took_ms = 0.0;
  };

  bool connect(const std::string & host, std::uint16_t port, int timeout_ms, std::string * why);
  Result call(const std::string & command, int timeout_ms);
  // Without waiting: takes what has already come and drops each whole frame that is the late
  // reply to an unanswered command, so the link is in step again once every one has come.
  // Stops at the first frame that answers none of them (left for the next call to judge).
  // Takes at most kSkipLateRepliesBytes and kSkipLateRepliesFor; past either, it stops, and
  // the link stays out of step unless every late reply was among what it took.
  // Returns how many bytes it took off the connection.
  std::size_t skip_late_replies();
  static constexpr std::size_t kSkipLateRepliesBytes = 4096;
  static constexpr std::chrono::milliseconds kSkipLateRepliesFor{2};
  // More unread than this, and no reply in it, is no controller this driver can follow: the
  // bytes are dropped and the link stays out of step until it is closed (Codex, on #8, round 2).
  static constexpr std::size_t kMaxBufferedBytes = 16384;
  void close();
  bool connected() const {return socket_.is_open();}
  // Out of step: a call went unanswered, or more came than any reply (kMaxBufferedBytes).
  bool poisoned() const {return !unanswered_.empty() || overflowed_;}
  std::size_t buffered_bytes() const {return buffer_.size();}  // for the tests

private:
  TcpSocket socket_;
  std::string buffer_;
  std::vector<std::string> unanswered_;
  bool overflowed_ = false;
  // Appends, or, past kMaxBufferedBytes, drops everything and is out of step. False then.
  bool take_in(const std::uint8_t * data, std::size_t n);
};

std::string outcome_name(DashboardLink::Outcome outcome);

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__DASHBOARD_LINK_HPP_
