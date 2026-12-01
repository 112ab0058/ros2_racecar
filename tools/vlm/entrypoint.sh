#!/usr/bin/env bash
set -e

if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
fi

if [ -f "/opt/venv/bin/activate" ]; then
    # shellcheck disable=SC1091
    source "/opt/venv/bin/activate"
fi

VENV_SITE="/opt/venv/lib/python3.12/site-packages"
if [ -d "${VENV_SITE}" ]; then
    case ":${PYTHONPATH:-}:" in
        *":${VENV_SITE}:"*) ;;
        *) export PYTHONPATH="${VENV_SITE}${PYTHONPATH:+:${PYTHONPATH}}" ;;
    esac
fi

if [ -f "/workspace/ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "/workspace/ws/install/setup.bash"
fi

exec "$@"
