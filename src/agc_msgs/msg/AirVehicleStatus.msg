uint16 VERSION=2

std_msgs/Header header
uint16 schema_version
bool armed
# True only when external control is active and the backend has not entered failsafe.
bool offboard
# False if readiness checks fail or the backend is in failsafe.
bool preflight_pass
# Position estimate is valid and current (synthetic for the kinematic backend).
bool ekf_valid
string backend_mode
# Faults override readiness and control authority; unknown backend state is unsafe.
bool failsafe
uint8 nav_state
uint8 NAV_UNKNOWN=0
uint8 NAV_OFFBOARD=1
uint8 NAV_OTHER=2
uint8 arming_state
uint8 ARM_UNKNOWN=0
uint8 ARM_DISARMED=1
uint8 ARM_ARMED=2
