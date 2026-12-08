#!/usr/bin/env bash
# Orin: called by tools/real/deploy.cmd after the packages arrive in
# ~/racecar_ws/.deploy. Replaces the old copies in ~/racecar_ws/src (delete
# first, so files removed from the repo do not linger), clears their old
# build/install output (stale output caused StopIteration on 2026-10-16) and
# builds. Touches only the packages listed below.
set -eo pipefail

WS="${WS:-$HOME/racecar_ws}"
STAGE="$WS/.deploy"
PKGS=(wro2026_base_r550 wro2026_lidar_n10p wro2026_description wro2026_bringup wro2026_sim_r550 wro2026_imitation wro2026_camera_c70 qwen3vl_interfaces qwen3vl_ros)

if [ "${1:-}" = "--list-pkgs" ]; then
    printf '%s\n' "${PKGS[@]}"
    exit 0
fi

for p in "${PKGS[@]}"; do
    if [ ! -d "$STAGE/src/$p" ]; then
        echo "missing $p in the upload, nothing changed" >&2
        exit 1
    fi
done

mkdir -p "$WS/src"
for p in "${PKGS[@]}"; do
    rm -rf "$WS/src/$p" "$WS/build/$p" "$WS/install/$p"
    mv "$STAGE/src/$p" "$WS/src/"
done
mkdir -p "$WS/tools"
# e.g. bash ~/racecar_ws/tools/orin_check.sh, python3 ~/racecar_ws/tools/cam_calib_capture.py
cp "$STAGE"/tools/real/orin_*.sh "$STAGE"/tools/real/analyze_*.py \
   "$STAGE"/tools/real/cam_*.py "$STAGE"/tools/real/calibrate_*.py \
   "$STAGE"/tools/real/lidar_*.py "$STAGE"/tools/real/replay_*.py \
   "$STAGE"/tools/real/start_*.py "$STAGE"/tools/real/orin_*.py \
   "$STAGE"/tools/real/field_report.py "$STAGE"/tools/real/map_measure.py \
   "$STAGE"/tools/real/scan_align.py "$STAGE"/tools/real/make_run_video.py \
   "$STAGE"/tools/real/rebuild_map.py "$STAGE"/tools/real/steer_lag.py \
   "$STAGE"/tools/real/r550-*.service "$WS/tools/"
rm -rf "$STAGE"

if [ "${SKIP_COLCON:-0}" = "1" ]; then
    echo "Staged (SKIP_COLCON=1) in $WS: ${PKGS[*]}"
    exit 0
fi

source /opt/ros/jazzy/setup.bash
VENV_SP="/opt/venv/lib/python3.12/site-packages"
if [ -d "$VENV_SP" ]; then
    case ":${PYTHONPATH:-}:" in
        *":$VENV_SP:"*) ;;
        *) export PYTHONPATH="$VENV_SP${PYTHONPATH:+:$PYTHONPATH}" ;;
    esac
fi
cd "$WS"
colcon build --packages-select "${PKGS[@]}"

echo
echo "Built: ${PKGS[*]}"
echo "New terminals: source ~/racecar_ws/install/setup.bash"
