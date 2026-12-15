// The one connection to the command port (29999), shared by the hardware components of one
// controller in one process.
//
// A Nova 2s takes ONE client on 29999 and everything goes through it: ServoJ, Stop(), power,
// alarms and IO (a second client is told "IP:Port has been occupied" and closed). So the arm
// (Nova2sSystem) and the dashboard (Nova2sDashboard, power / alarm / IO) cannot each open
// their own, the way UR's driver keeps its dashboard client apart from the motion interface.
// They share this one, found by host and port, inside the controller manager's process.
//
// Who may use it when:
// - `mutex` is held for every call, and by the dashboard for the whole of one request
//   (its command, and watching 30004 for what it changed), so a request and the arm's
//   activation never interleave.
// - `servoing` is true from the arm's activation until it has stopped after deactivation.
//   While it is true the servo thread owns the port, and the dashboard refuses every request.
#ifndef INOU_NOVA2S_DRIVER__SHARED_LINK_HPP_
#define INOU_NOVA2S_DRIVER__SHARED_LINK_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "inou_nova2s_driver/dashboard_link.hpp"

namespace inou_nova2s_driver
{

struct SharedLink
{
  std::mutex mutex;
  DashboardLink link;     // guarded by mutex
  bool servoing = false;  // guarded by mutex
  // Which arm component servos: only it may say it has stopped. Another arm on the same
  // controller is not activated while one servos (Codex, on #2). Guarded by mutex.
  const void * servo_owner = nullptr;
  // A reply that never came, or an error of the arm: unusable, whatever the socket says, until
  // a component is configured again (Codex, on #2). Guarded by mutex.
  bool out_of_step = false;
};

// The link for host:port, made on first use and gone when the last holder lets go
// (closing the connection).
std::shared_ptr<SharedLink> shared_link_for(const std::string & host, std::uint16_t port);

// With `shared.mutex` held: makes `shared.link` a usable connection, reusing the one that is
// open and in step, or opening a new one and asking RobotMode() (a question that changes
// nothing) to learn that this is the controller's one client in TCP/IP control mode.
// Never reconnects while the arm is servoing. Only `configuring` (a component's on_configure,
// a person's act) reopens a link that is out of step. False with `why` otherwise.
bool open_shared_link(
  SharedLink & shared, const std::string & host, std::uint16_t port, int timeout_ms,
  bool configuring, std::string * why);

}  // namespace inou_nova2s_driver

#endif  // INOU_NOVA2S_DRIVER__SHARED_LINK_HPP_
