// The fake controller on its own, for bringing the whole ROS side up without an arm. TEST ONLY.
//   fake_nova2s_server [dashboard_port] [feedback_port]   (defaults 29999 30004, on 127.0.0.1)
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "fake_nova2s.hpp"

namespace
{
volatile std::sig_atomic_t quit = 0;
void on_signal(int) {quit = 1;}
}

int main(int argc, char ** argv)
{
  const auto dashboard = static_cast<std::uint16_t>(argc > 1 ? std::atoi(argv[1]) : 29999);
  const auto feedback = static_cast<std::uint16_t>(argc > 2 ? std::atoi(argv[2]) : 30004);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  grinding_nova2s_driver::FakeNova2s fake(dashboard, feedback);
  std::printf(
    "FAKE Nova 2s (not a robot) on 127.0.0.1: commands %u, feedback %u\n",
    fake.dashboard_port(), fake.feedback_port());
  std::fflush(stdout);
  std::size_t seen = 0;
  while (!quit) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto sentences = fake.sentences();
    for (; seen < sentences.size(); ++seen) {
      if (sentences[seen].rfind("ServoJ(", 0) != 0) {
        std::printf("fake got: %s\n", sentences[seen].c_str());
      }
    }
    std::fflush(stdout);
  }
  std::printf("fake: %zu ServoJ in all\n", fake.count("ServoJ"));
  return 0;
}
