#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

REPO_DIR="${R550_REPO_DIR:-${DEFAULT_REPO_DIR}}"
WS_DIR="${R550_WS_DIR:-}"
VAR_DIR="${R550_VAR_DIR:-}"

STAGE_ONLY=0
DO_PULL=0
ALLOW_MISSING=0

usage() {
    cat <<'EOF'
Usage: sync_and_build.sh [OPTIONS]

Synchronize runtime ROS 2 packages from R550_REPO_DIR into sibling R550_WS_DIR,
initialize R550_VAR_DIR subdirectories, run colcon build, and write BUILD_INFO.json.

Options:
  --repo PATH       Override R550_REPO_DIR (default: derived from script location)
  --ws PATH         Override R550_WS_DIR (default: <parent_of_repo>/ws)
  --var PATH        Override R550_VAR_DIR (default: <parent_of_repo>/var)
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

# Why: resolve relative REPO_DIR (e.g. ".") before taking dirname so sibling ws/var never land inside repo.
if [ -d "${REPO_DIR}" ]; then
    REPO_DIR="$(cd "${REPO_DIR}" && pwd)"
fi
SIBLING_ROOT="$(dirname "${REPO_DIR}")"
# Ref: docs/REFERENCE.md#ENV-CONFIG (dynamic sibling workspace and var paths)
WS_DIR="${WS_DIR:-${SIBLING_ROOT}/ws}"
VAR_DIR="${VAR_DIR:-${SIBLING_ROOT}/var}"

PYTHON_BIN="python3"
CMAKE_PY_ARGS=()
if [ -x "/opt/venv/bin/python3" ]; then
    PYTHON_BIN="/opt/venv/bin/python3"
    export PATH="/opt/venv/bin:${PATH}"
    # Why: bind CMake and ament_python shebangs to /opt/venv so numpy<2 and pip deps resolve without PYTHONPATH hacks.
    # Ref: docs/REFERENCE.md#ENV-CONFIG
    CMAKE_PY_ARGS=(
        --cmake-args
        "-DPython3_EXECUTABLE=${PYTHON_BIN}"
        "-DPYTHON_EXECUTABLE=${PYTHON_BIN}"
    )
fi

OPS_PY="${REPO_DIR}/tools/workspace_ops.py"
if [ ! -f "${OPS_PY}" ]; then
    OPS_PY="${SCRIPT_DIR}/workspace_ops.py"
fi

"${PYTHON_BIN}" "${OPS_PY}" validate --repo "${REPO_DIR}" --ws "${WS_DIR}" --var "${VAR_DIR}"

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
STAGED_STR="$("${PYTHON_BIN}" "${OPS_PY}" "${STAGE_ARGS[@]}")"
read -r -a STAGED_PKGS <<< "${STAGED_STR}"

if [ "${STAGE_ONLY}" -eq 0 ] && [ "${#STAGED_PKGS[@]}" -gt 0 ]; then
    if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
        set +u
        # shellcheck disable=SC1090
        source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
        set -u
    fi
    (
        cd "${WS_DIR}"
        if [ "${#CMAKE_PY_ARGS[@]}" -gt 0 ]; then
            if "${PYTHON_BIN}" -c "import colcon_core" >/dev/null 2>&1; then
                "${PYTHON_BIN}" -m colcon build --packages-select "${STAGED_PKGS[@]}" "${CMAKE_PY_ARGS[@]}"
            else
                colcon build --packages-select "${STAGED_PKGS[@]}" "${CMAKE_PY_ARGS[@]}"
            fi
        else
            colcon build --packages-select "${STAGED_PKGS[@]}"
        fi
    )
fi

INFO_ARGS=(write-build-info --repo "${REPO_DIR}" --ws "${WS_DIR}" --var "${VAR_DIR}")
[ "${STAGE_ONLY}" -eq 1 ] && INFO_ARGS+=(--stage-only)
if [ "${#STAGED_PKGS[@]}" -gt 0 ]; then
    INFO_ARGS+=(--packages "${STAGED_PKGS[@]}")
fi
"${PYTHON_BIN}" "${OPS_PY}" "${INFO_ARGS[@]}"
