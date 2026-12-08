#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

REPO_DIR="${R550_REPO_DIR:-/srv/projects/wro_r550-ros2-racecar}"
if [ -z "${R550_REPO_DIR:-}" ] && [ ! -f "${REPO_DIR}/tools/runtime_packages.txt" ] && [ -f "${DEFAULT_REPO_DIR}/tools/runtime_packages.txt" ]; then
    REPO_DIR="${DEFAULT_REPO_DIR}"
fi
WS_DIR="${R550_WS_DIR:-/srv/projects/ws}"
VAR_DIR="${R550_VAR_DIR:-/srv/projects/var}"

STAGE_ONLY=0
DO_PULL=0
ALLOW_MISSING=0

usage() {
    cat <<'EOF'
Usage: sync_and_build.sh [OPTIONS]

Synchronize runtime ROS 2 packages from R550_REPO_DIR into sibling R550_WS_DIR,
initialize R550_VAR_DIR subdirectories, run colcon build, and write BUILD_INFO.json.

Options:
  --repo PATH       Override R550_REPO_DIR (default: /srv/projects/wro_r550-ros2-racecar)
  --ws PATH         Override R550_WS_DIR (default: /srv/projects/ws)
  --var PATH        Override R550_VAR_DIR (default: /srv/projects/var)
  --stage-only      Stage packages, init var, and write BUILD_INFO.json without colcon build
  --pull            git pull --ff-only in repo and re-exec latest sync_and_build.sh
  --allow-missing   Skip packages in runtime_packages.txt not yet present in repo/src
  -h, --help        Show this help
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --repo)
            [ "$#" -ge 2 ] || { echo "ERROR: --repo requires a path" >&2; exit 2; }
            REPO_DIR="$2"
            shift 2
            ;;
        --ws)
            [ "$#" -ge 2 ] || { echo "ERROR: --ws requires a path" >&2; exit 2; }
            WS_DIR="$2"
            shift 2
            ;;
        --var)
            [ "$#" -ge 2 ] || { echo "ERROR: --var requires a path" >&2; exit 2; }
            VAR_DIR="$2"
            shift 2
            ;;
        --stage-only)
            STAGE_ONLY=1
            shift
            ;;
        --pull)
            DO_PULL=1
            shift
            ;;
        --allow-missing)
            ALLOW_MISSING=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "ERROR: unknown argument: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

OPS_PY="${REPO_DIR}/tools/workspace_ops.py"
if [ ! -f "${OPS_PY}" ]; then
    OPS_PY="${SCRIPT_DIR}/workspace_ops.py"
fi

python3 "${OPS_PY}" validate --repo "${REPO_DIR}" --ws "${WS_DIR}" --var "${VAR_DIR}"

if [ "${DO_PULL}" -eq 1 ]; then
    if ! git -C "${REPO_DIR}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        echo "ERROR: ${REPO_DIR} is not a git worktree; cannot --pull" >&2
        exit 1
    fi
    git -C "${REPO_DIR}" pull --ff-only
    FORWARD_ARGS=(--repo "${REPO_DIR}" --ws "${WS_DIR}" --var "${VAR_DIR}")
    [ "${STAGE_ONLY}" -eq 1 ] && FORWARD_ARGS+=(--stage-only)
    [ "${ALLOW_MISSING}" -eq 1 ] && FORWARD_ARGS+=(--allow-missing)
    exec bash "${REPO_DIR}/tools/sync_and_build.sh" "${FORWARD_ARGS[@]}"
fi

STAGE_ARGS=(stage --repo "${REPO_DIR}" --ws "${WS_DIR}" --var "${VAR_DIR}")
[ "${ALLOW_MISSING}" -eq 1 ] && STAGE_ARGS+=(--allow-missing)
STAGED_STR="$(python3 "${OPS_PY}" "${STAGE_ARGS[@]}")"
read -r -a STAGED_PKGS <<< "${STAGED_STR}"

if [ "${STAGE_ONLY}" -eq 0 ] && [ "${#STAGED_PKGS[@]}" -gt 0 ]; then
    if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
        set +u
        # shellcheck disable=SC1090
        source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
        set -u
    fi
    VENV_SP="/opt/venv/lib/python3.12/site-packages"
    if [ -d "${VENV_SP}" ]; then
        case ":${PYTHONPATH:-}:" in
            *":${VENV_SP}:"*) ;;
            *) export PYTHONPATH="${VENV_SP}${PYTHONPATH:+:${PYTHONPATH}}" ;;
        esac
    fi
    (
        cd "${WS_DIR}"
        colcon build --packages-select "${STAGED_PKGS[@]}"
    )
fi

INFO_ARGS=(write-build-info --repo "${REPO_DIR}" --ws "${WS_DIR}" --var "${VAR_DIR}")
[ "${STAGE_ONLY}" -eq 1 ] && INFO_ARGS+=(--stage-only)
if [ "${#STAGED_PKGS[@]}" -gt 0 ]; then
    INFO_ARGS+=(--packages "${STAGED_PKGS[@]}")
fi
python3 "${OPS_PY}" "${INFO_ARGS[@]}"
