# The Nova 2s's own state, from the newest 30004 packet, as the dashboard hardware reads it.
# Shown, never used to decide: stopping is the controller's and the external safeguards'.
builtin_interfaces/Time stamp
# false while no packet is fresher than the hardware's stale_after_ms: every field below
# then says nothing.
bool fresh
float64 feedback_age_s
uint64 robot_mode
bool enabled
bool running
# ErrorStatus non-zero, or RobotMode ERROR (9): as the driver refuses power requests.
bool alarm
uint8 collision_state
# SafetyState (offset 1420) as it came, and its active-low bits read. When all eight bits are
# 0 the byte is unreadable (a firmware that leaves it empty sends that too): `readable` false.
uint8 safety_state_raw
bool readable
bool emergency_stop
bool protective_stop
bool reduced_mode
bool not_stopped
bool moving
bool system_emergency_stop
bool user_emergency_stop
