// What the <hardware> and <joint> parameters of the ros2_control tag must say.
//
// NOTHING THE VENDOR DOES NOT PUBLISH HAS A DEFAULT. Which controller axis is which URDF
// joint, its sign, the streaming period, the limits and the timeouts all come from the
// description (config/nova2s_hardware_template.yaml), or the hardware refuses to load.
// Only the vendor's published port numbers have defaults.
#ifndef GRINDING_NOVA2S_DRIVER__CONFIG_HPP_
#define GRINDING_NOVA2S_DRIVER__CONFIG_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "hardware_interface/hardware_info.hpp"

namespace grinding_nova2s_driver
{

struct JointMap
{
  std::size_t controller_axis = 0;  // 0-based index into the controller's J1..J6
  double direction = 1.0;           // +1 or -1: URDF joint = direction x controller axis
  // The travel a command may ask for, in degrees in the URDF's sense. No default; only read
  // when commanding. A target outside it stops the arm.
  double min_deg = 0.0;
  double max_deg = 0.0;
};

struct DriverConfig
{
  std::string robot_ip;
  std::uint16_t dashboard_port = 29999;
  std::uint16_t feedback_port = 30004;

  // true: read 30004 only. 29999 is never opened and no command interface is exported, so
  // no controller can claim this arm.
  bool read_only = true;

  int servo_period_ms = 0;          // one ServoJ every period, with t = period
  double servo_aheadtime = 0.0;     // ServoJ aheadtime, [20, 100]
  double servo_gain = 0.0;          // ServoJ gain, [200, 1000]
  std::uint64_t max_queued_servo = 0;
  double max_joint_velocity_deg_s = 0.0;
  double at_rest_below_deg_s = 0.0;
  int reply_timeout_ms = 0;         // a ServoJ reply later than this stops the arm
  int stale_after_ms = 0;           // a feedback packet older than this is not believed
  int stop_timeout_ms = 0;          // how long Stop() and the stopping are watched
  int connect_timeout_ms = 0;

  std::string joint_map_checked_by;   // who moved each joint and saw the mapping hold
  std::string limits_checked_by;      // who chose the period, the velocity and the timeouts

  std::array<JointMap, 6> joints{};   // in URDF joint order (the <joint> tags' order)
};

std::optional<DriverConfig> parse_config(
  const hardware_interface::HardwareInfo & info, std::string * why);

}  // namespace grinding_nova2s_driver

#endif  // GRINDING_NOVA2S_DRIVER__CONFIG_HPP_
