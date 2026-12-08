"""Launch description for the R550 Unified Web Console (:9443)."""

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
                description="HTTPS/WSS listen port for R550 Unified Web Console",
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
