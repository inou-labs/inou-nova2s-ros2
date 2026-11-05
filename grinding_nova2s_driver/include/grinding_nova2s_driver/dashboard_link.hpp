// The one connection to the command port (29999): one sentence out, one reply back.
//
// A call that is not answered in time leaves the link POISONED: its reply may still come,
// and the protocol has no id to tell it from the next one. A poisoned link is only ever used
// for Stop(), and frames that answer the unanswered commands are skipped while waiting.
// Nothing is ever re-sent.
#ifndef GRINDING_NOVA2S_DRIVER__DASHBOARD_LINK_HPP_
#define GRINDING_NOVA2S_DRIVER__DASHBOARD_LINK_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "grinding_nova2s_driver/dashboard.hpp"
#include "grinding_nova2s_driver/tcp_socket.hpp"

namespace grinding_nova2s_driver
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
  void close();
  bool connected() const {return socket_.is_open();}
  bool poisoned() const {return !unanswered_.empty();}

private:
  TcpSocket socket_;
  std::string buffer_;
  std::vector<std::string> unanswered_;
};

std::string outcome_name(DashboardLink::Outcome outcome);

}  // namespace grinding_nova2s_driver

#endif  // GRINDING_NOVA2S_DRIVER__DASHBOARD_LINK_HPP_
