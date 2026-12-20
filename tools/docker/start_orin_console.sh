#!/usr/bin/env bash
set -euo pipefail

# Ref: docs/REFERENCE.md#ENV-CONFIG (fixed container-side workspace mount)
WS_DIR="${R550_WS_DIR:-/srv/projects/ws}"
REPO_DIR="${R550_REPO_DIR:-/srv/projects/repo}"

# Why: build runtime packages on first boot when install/r550_web is absent.
if [ ! -d "${WS_DIR}/install/r550_web" ]; then
    bash "${REPO_DIR}/tools/sync_and_build.sh"
fi

# Why: ROS 2 setup.bash and venv activate may reference unset variables under `set -u`.
set +u
if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
fi

if [ -f "/opt/venv/bin/activate" ]; then
    # shellcheck disable=SC1091
    source "/opt/venv/bin/activate"
fi

if [ -f "${WS_DIR}/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${WS_DIR}/install/setup.bash"
fi
set -u

exec ros2 launch r550_web web.launch.py
