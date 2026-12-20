"""Launch description for R550 Control Console (:9443) and Telemetry Monitor (:9444)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Return LaunchDescription launching r550_web web_console."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value="9443",
                description="Listen port for R550 Control Console (HTTP/WS by default; HTTPS/WSS when tls:=true)",
            ),
            DeclareLaunchArgument(
                "tls",
                default_value="false",
                description="Enable HTTPS/WSS on Control Console port (default: false)",
            ),
            DeclareLaunchArgument(
                "monitor_port",
                default_value="9444",
                description="HTTP/WS listen port for R550 read-only Telemetry Monitor",
            ),
            DeclareLaunchArgument(
                "var_dir",
                default_value="/srv/projects/var",
                description="Persistent runtime var directory",
            ),
            DeclareLaunchArgument(
                "ws_dir",
                default_value="/srv/projects/ws",
                description="Sibling runtime workspace directory",
            ),
            DeclareLaunchArgument(
                "autostart_stack",
                default_value="false",
                description="Whether to auto-start the ROS stack on console startup",
            ),
            SetEnvironmentVariable("R550_WEB_PORT", LaunchConfiguration("port")),
            SetEnvironmentVariable("R550_WEB_TLS", LaunchConfiguration("tls")),
            SetEnvironmentVariable("R550_MONITOR_PORT", LaunchConfiguration("monitor_port")),
            SetEnvironmentVariable("R550_VAR_DIR", LaunchConfiguration("var_dir")),
            SetEnvironmentVariable("R550_WS_DIR", LaunchConfiguration("ws_dir")),
            SetEnvironmentVariable(
                "R550_AUTOSTART_STACK", LaunchConfiguration("autostart_stack")
            ),
            Node(
                package="r550_web",
                executable="web_console",
                name="r550_web_console",
                output="screen",
            ),
        ]
    )
