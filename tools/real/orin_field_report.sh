#!/usr/bin/env bash
# Orin: field results for the report (E1 localisation, E4 rule vs network). NO MOTORS:
# it only reads the bags and logs of orin_auto.sh runs.
#
#   bash ~/racecar_ws/tools/orin_field_report.sh [run folder ...]   # default: today's runs
#
# Writes ~/r550_map/report_<time>.txt (and prints it) and report_<time>_stops.png (every
# latch on one field, 2026-11-30). Tape readings for E1: put
# <run>/tape.txt (four numbers, cm: left rear wheel forward, out; left front wheel
# forward, out) before running this. See tools/field_report.py.
set -o pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/racecar_ws/install/setup.bash"
OUT="$HOME/r550_map/report_$(date +%Y%m%d_%H%M%S).txt"
python3 "$HOME/racecar_ws/tools/field_report.py" --plot "${OUT%.txt}_stops.png" "$@" 2>&1 | tee "$OUT"
echo "saved $OUT"
