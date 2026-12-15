#include "inou_nova2s_driver/shared_link.hpp"

#include <map>
#include <utility>

#include "inou_nova2s_driver/dashboard.hpp"

namespace inou_nova2s_driver
{

std::shared_ptr<SharedLink> shared_link_for(const std::string & host, std::uint16_t port)
{
  static std::mutex registry_mutex;
  static std::map<std::pair<std::string, std::uint16_t>, std::weak_ptr<SharedLink>> registry;
  std::lock_guard<std::mutex> lock(registry_mutex);
  auto & slot = registry[{host, port}];
  if (auto existing = slot.lock()) {return existing;}
  auto made = std::make_shared<SharedLink>();
  slot = made;
  return made;
}

bool open_shared_link(
  SharedLink & shared, const std::string & host, std::uint16_t port, int timeout_ms,
  bool configuring, std::string * why)
{
  if (shared.out_of_step && !configuring) {
    if (why) {*why = "the command port is out of step (a lost reply or an error); configure again";}
    return false;
  }
  if (!shared.out_of_step && shared.link.connected() && !shared.link.poisoned()) {return true;}
  if (shared.servoing) {
    if (why) {*why = "the arm is servoing on a connection that is not usable; it has to stop first";}
    return false;
  }
  if (!shared.link.connect(host, port, timeout_ms, why)) {return false;}
  auto r = shared.link.call("RobotMode()", timeout_ms);
  if (r.outcome != DashboardLink::Outcome::kAnswered || r.reply.error_id != 0) {
    if (why) {
      *why = "RobotMode() got " + outcome_name(r.outcome) + " (" +
        (r.outcome == DashboardLink::Outcome::kAnswered ?
        explain_error_id(r.reply.error_id) : std::string("-")) + "); the controller said " +
        (r.said.empty() ? std::string("nothing") : "\"" + r.said + "\"") + ", " +
        explain_refusal(r.said);
    }
    shared.link.close();
    // A probe that failed leaves it out of step: only another configure tries again (Codex, on #2).
    shared.out_of_step = true;
    return false;
  }
  shared.out_of_step = false;
  return true;
}

}  // namespace inou_nova2s_driver
