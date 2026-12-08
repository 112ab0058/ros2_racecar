# Safety Gate authorization heartbeat sent by Web Console / Mission State Machine.
builtin_interfaces/Time stamp

# Authorized mode: IDLE | TELEOP | AUTONOMOUS | ESTOP
string mode

# True requires continuous hold-to-run heartbeat (< 0.35 s timeout);
# False permits autonomous connection monitoring (< 0.5 s timeout).
bool strict_hold

# Heartbeat origin identifier (e.g., web_console, mission, cli)
string source
