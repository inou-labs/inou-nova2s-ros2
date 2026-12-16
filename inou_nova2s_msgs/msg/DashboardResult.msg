# What one dashboard request ended in. The codes are Nova2sDashboard's RequestResult
# (inou_nova2s_driver/nova2s_dashboard.hpp), and the controller says them in words too.
uint8 NONE=0
uint8 DONE=1
uint8 BUSY=2
uint8 INVALID=3
uint8 ARM_SERVOING=4
uint8 PORT_UNUSABLE=5
uint8 NO_FEEDBACK=6
uint8 WRONG_STATE=7
uint8 MOVING=8
uint8 ALARM=9
uint8 CONTROLLER_REFUSED=10
# No reply in time: it may or may not have run (read the state to know). The next request
# opens a new connection.
uint8 NO_ANSWER=11
uint8 NOT_REACHED=12
uint8 STILL_IN_ALARM=13
# The arm moved after ClearError(); Stop() was tried. Whether it was sent and whether the arm
# stopped are unknown.
uint8 MOVED_AFTER_CLEAR=14
uint8 READBACK_DIFFERS=15
uint8 CANCELLED=16                   # taken, then the dashboard hardware was deactivated before it started
# The request never reached the hardware, or no answer came within the controller's timeout.
uint8 NOT_ANSWERED_BY_HARDWARE=100

uint8 code
string meaning
# A power request: the RobotMode seen in a packet after the reply. IO: the level read.
# NaN when there is none.
float64 value
# The controller's ErrorID when it refused (CONTROLLER_REFUSED), else 0.
int32 error_id
