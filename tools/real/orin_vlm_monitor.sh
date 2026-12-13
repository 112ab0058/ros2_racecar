#!/usr/bin/env bash
# Orin: VLM inference monitor - read-only sampling, never publishes to ROS
# control topics and never triggers inference. For the standalone
# C70 + VLM test (README scenario 3): camera terminal + vlm_node terminal
# run as usual; this script runs in a third SSH terminal.
#
#   bash tools/real/orin_vlm_monitor.sh [--seconds N] [--interval 2]
#
# Every sample (default 2 s) appends one row to system.csv and prints one
# line: MemAvailable/swap, cpu/gpu/tj temperatures, vlm_node & ollama
# CPU%/RSS, and `curl /api/ps` (loaded model size/processor, empty while a
# load keeps aborting). A background subscriber records each
# /qwen3vl/result (receive time, latency, frame age, text length - never
# the image) to results.csv. Timeout attempts publish nothing by design,
# so attempts must be counted from the vlm_node terminal log timestamps
# (error lines), aligned by wall clock against system.csv.
#
# Stop with Ctrl+C or after --seconds. Output: ~/r550_vlm_check/<time>/
# (system.csv, results.csv, summary.txt). GPU% needs tegrastats (root);
# without it the CSV still carries temps/RAM/CPU, which is what separates
# "cold load never finishes" from "steady inference too slow" from
# "thermal creep".
set -u

SECONDS_TOTAL=0
INTERVAL=2
while [ $# -gt 0 ]; do
    case "$1" in
        --seconds) SECONDS_TOTAL="${2:?missing value}"; shift 2 ;;
        --interval) INTERVAL="${2:?missing value}"; shift 2 ;;
        -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
        *) echo "unknown arg: $1" >&2; exit 2 ;;
    esac
done

ROOT="$HOME/r550_vlm_check"
OUT="$ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
SYS_CSV="$OUT/system.csv"
RES_CSV="$OUT/results.csv"
echo "t_epoch,mem_avail_mb,swap_used_mb,load1,vlm_cpu_pct,vlm_rss_mb,ollama_cpu_pct,ollama_rss_mb,runner_rss_mb,cpu_temp_c,gpu_temp_c,tj_temp_c,api_ps_models,api_ps_size_gb,api_ps_processor" > "$SYS_CSV"
echo "recv_t_epoch,frame_stamp_s,latency_s,frame_age_s,text_len" > "$RES_CSV"

set +u  # ROS setup.bash references variables that are unset in a fresh shell
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash 2>/dev/null || true
# shellcheck disable=SC1091
[ -f "$HOME/racecar_ws/install/setup.bash" ] && source "$HOME/racecar_ws/install/setup.bash" 2>/dev/null || true
set -u

snap_params() {  # vlm_node runtime params at start; empty if node absent
    for p in timeout interval paused model; do
        v=$(ros2 param get /vlm_node "$p" 2>/dev/null | awk '{print $NF}') && [ -n "$v" ] && echo "$p=$v"
    done
}
PARAMS_BEFORE=$(snap_params)

RESULT_PID=""
if python3 -c "import rclpy" >/dev/null 2>&1; then
    python3 - "$RES_CSV" <<'PY' &
import sys, time
import rclpy
from rclpy.node import Node
from qwen3vl_interfaces.msg import InferenceResult

path = sys.argv[1]
rclpy.init()
node = Node("vlm_result_logger")

def cb(msg):
    recv = time.time()
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    with open(path, "a") as f:
        f.write(f"{recv:.3f},{stamp:.3f},{msg.latency:.3f},{recv - stamp:.3f},{len(msg.text)}\n")

node.create_subscription(InferenceResult, "/qwen3vl/result", cb, 10)
try:
    rclpy.spin(node)
except Exception:
    pass
finally:
    try:
        node.destroy_node(); rclpy.shutdown()
    except Exception:
        pass
PY
    RESULT_PID=$!
else
    echo "WARN: rclpy/qwen3vl_interfaces unavailable - results.csv stays empty" | tee -a "$OUT/summary.txt"
fi

cleanup() {
    # TERM (not INT): a setsid/background launch inherits SIGINT ignored, and
    # an unbounded wait here would hang the trap forever.
    if [ -n "$RESULT_PID" ]; then
        kill -TERM "$RESULT_PID" 2>/dev/null
        for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
            kill -0 "$RESULT_PID" 2>/dev/null || break
            sleep 0.1
        done
        kill -9 "$RESULT_PID" 2>/dev/null
        wait "$RESULT_PID" 2>/dev/null
    fi
}
trap 'cleanup; summarize; exit 0' INT TERM

temp_c() {  # thermal zone type -> temp C (empty if unavailable)
    local z t
    for z in /sys/class/thermal/thermal_zone*; do
        [ "$(cat "$z/type" 2>/dev/null)" = "$1" ] || continue
        t=$(cat "$z/temp" 2>/dev/null) && [ -n "$t" ] && awk -v r="$t" 'BEGIN{printf "%.1f", r/1000}'
        return
    done
}

proc_cpu_rss() {  # pgrep pattern -> "cpu_pct rss_mb" (first match, else "- -")
    local pid cpu rss
    pid=$(pgrep -f "$1" | head -1)
    [ -n "$pid" ] || { echo "- -"; return; }
    read -r cpu rss < <(ps -o %cpu=,rss= -p "$pid" 2>/dev/null)
    [ -n "$rss" ] && echo "$cpu $((rss / 1024))" || echo "- -"
}

runner_rss() {  # sum RSS of all llama-server runner processes
    local pids total=0 pid rss
    pids=$(pgrep -f llama-server || true)
    for pid in $pids; do
        rss=$(ps -o rss= -p "$pid" 2>/dev/null | tr -d ' ') && [ -n "$rss" ] && total=$((total + rss))
    done
    [ "$total" -gt 0 ] && echo $((total / 1024)) || echo "-"
}

api_ps() {  # -> "n_models size_gb processor" from Ollama /api/ps
    local j
    j=$(curl -s -m 2 http://127.0.0.1:11434/api/ps 2>/dev/null) || { echo "- - -"; return; }
    python3 -c '
import json, sys
try:
    ms = json.load(sys.stdin).get("models", [])
except Exception:
    print("- - -"); sys.exit()
if not ms:
    print("0 - -")
else:
    m = ms[0]
    print(len(ms), round(m.get("size", 0) / 1e9, 2), str(m.get("details", {}).get("processor", "?")).replace(" ", "_"))
' <<< "$j" 2>/dev/null || echo "- - -"
}

summarize() {
    local sum="$OUT/summary.txt" params_after
    params_after=$(snap_params)
    {
        echo "=== VLM monitor summary $OUT ==="
        echo "params at start: ${PARAMS_BEFORE:-<vlm_node not found>}"
        echo "params at stop : ${params_after:-<vlm_node not found>}"
        awk -F, 'NR>1 {
            n++
            if (min=="" || $2<min) min=$2
            if ($3>maxswap) maxswap=$3
            if ($10>maxcpu) maxcpu=$10
            if ($11>maxgpu) maxgpu=$11
            if ($12>maxtj) maxtj=$12
            if ($6>maxrss) maxrss=$6
            if ($13>0) loaded++
        } END {
            printf "system samples: %d (interval %ss)\n", n, "'"$INTERVAL"'"
            printf "MemAvailable min: %s MB | swap used max: %s MB\n", min, maxswap+0
            printf "temps max: cpu %s gpu %s tj %s (C)\n", maxcpu+0, maxgpu+0, maxtj+0
            printf "vlm_node RSS max: %s MB | samples with a model resident: %s/%s\n", maxrss+0, loaded+0, n
        }' "$SYS_CSV"
        awk -F, 'NR>1 {a[++n]=$3} END{
            if (!n) { print "results: 0 (all attempts timed out, or vlm paused the whole run)"; exit }
            for (i=1;i<=n;i++) for (j=i+1;j<=n;j++) if (a[j]<a[i]) {t=a[i];a[i]=a[j];a[j]=t}
            p95 = int(n*0.95)+1; if (p95>n) p95=n
            printf "results: %d | latency median %.2fs p95 %.2fs max %.2fs\n", n, a[int((n+1)/2)], a[p95], a[n]
        }' "$RES_CSV"
        echo "attempt/timeout counts + exact error text: count 'Inference request failed' lines in the vlm_node terminal log by wall clock."
        echo "model resident in most samples but every attempt ~timeout seconds long => steady inference too slow."
        echo "model never resident, runner RSS flickers, errors every timeout+interval => load never completes/aborts (check: sudo journalctl -u ollama)."
    } >> "$sum"
    cat "$sum"
    echo "RESULT_DIR=$OUT"
}

echo "monitoring -> $OUT (interval ${INTERVAL}s, Ctrl+C to stop)"
START=$(date +%s)
while :; do
    now=$(date +%s)
    [ "$SECONDS_TOTAL" -gt 0 ] && [ $((now - START)) -ge "$SECONDS_TOTAL" ] && break
    mem_avail=$(awk '/MemAvailable/ {printf "%d", $2/1024}' /proc/meminfo)
    swap_used=$(awk '/SwapTotal/{t=$2} /SwapFree/{printf "%d", (t-$2)/1024}' /proc/meminfo)
    load1=$(awk '{printf "%.2f", $1}' /proc/loadavg)
    read -r vlm_cpu vlm_rss < <(proc_cpu_rss "qwen3vl_ros/lib/qwen3vl_ros/vlm_node")
    read -r ol_cpu ol_rss < <(proc_cpu_rss "/usr/local/bin/ollama serve")
    rn_rss=$(runner_rss)
    ct=$(temp_c cpu-thermal); gt=$(temp_c gpu-thermal); tj=$(temp_c tj-thermal)
    read -r n_models ps_size ps_proc < <(api_ps)
    echo "$now,$mem_avail,$swap_used,$load1,$vlm_cpu,$vlm_rss,$ol_cpu,$ol_rss,$rn_rss,$ct,$gt,$tj,$n_models,$ps_size,$ps_proc" >> "$SYS_CSV"
    printf '%s memAvail %sMB swapUsed %sMB load %s vlm %s%%/%sMB ollama %s%% runnerRSS %sMB cpuT %s gpuT %s tj %s models %s (%sGB %s)\n' \
        "$(date +%T)" "$mem_avail" "$swap_used" "$load1" "$vlm_cpu" "$vlm_rss" "$ol_cpu" "$rn_rss" "${ct:-?}" "${gt:-?}" "${tj:-?}" "$n_models" "$ps_size" "$ps_proc"
    sleep "$INTERVAL"
done

cleanup
summarize
