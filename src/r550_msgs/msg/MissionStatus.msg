# Mission State Machine status published by r550_mission.
builtin_interfaces/Time stamp

# Outer mode: IDLE | TELEOP | AUTONOMOUS | ESTOP
string outer_mode

# Inner sub-state (active during AUTONOMOUS):
# NONE | START_INIT | CRUISE_LAP | PASS_RED_RIGHT | PASS_GREEN_LEFT | PARK_PINK | FINISH_STOP
string inner_state

# Lap direction: auto | ccw | cw
string direction

int32 completed_laps
int32 target_laps

# Non-empty stop or fault reason (e.g., DONE, ESTOP, LOW_VOLTAGE, NAV_ABORT)
string stop_reason

bool safety_authorized
bool visual_events_enabled
