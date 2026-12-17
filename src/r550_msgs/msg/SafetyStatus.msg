# Safety Gate and chassis diagnostic status published by r550_base / sim bridge.
builtin_interfaces/Time stamp

# Current authorized mode: IDLE | TELEOP | AUTONOMOUS | ESTOP
string mode

# Active velocity command source: NONE | TELEOP | AUTONOMOUS
string active_source

# Active block reason: NONE | COMMANDS_DISABLED | IDLE_DISARMED | ESTOP |
# FEEDBACK_TIMEOUT | LOW_VOLTAGE | CMD_TIMEOUT | NON_FINITE | HEARTBEAT_TIMEOUT
string block_reason

bool commands_enabled
bool authorized
bool estop_latched
bool low_voltage_tripped

float64 battery_voltage_raw
float64 battery_voltage_filtered

bool gyro_bias_ready
float64 gyro_bias_z

# Final gated command output (m/s, rad/s)
float64 cmd_vx
float64 cmd_wz
