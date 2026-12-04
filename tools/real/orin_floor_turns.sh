#!/usr/bin/env bash
# Orin: full-lock turning radius ON THE FLOOR. MAKES THE CAR DRIVE (circles at 0.1 m/s).
#
#   bash ~/racecar_ws/tools/orin_floor_turns.sh          (full lock, 4 circles)
#   bash ~/racecar_ws/tools/orin_floor_turns.sh small    (small turns 0.75 m, 4 arcs)
#
# small (2026-12-04): the small turns bc_node sends since 2026-12-04 (turn_radius 0.75 m,
# for smoother straights). The rule and the predicted stop use the curvature those drive,
# interpolated from the measured 0.5 m and straight values (corner.driven_for: 0.72 m
# left, 0.57 m right); this measures it. 8 s per step: 4 s to settle, then the arc (about
# 60-75 deg); no full circle needed. A left arc moves the rear axle about 0.62 m forward
# and 0.36 m left, the car's corners reach about 0.85 m forward and 0.5 m to the side (2-D
# model of the car; 10 s steps reached 0.9 / 0.8 m: code review 2026-12-04).
#
# Why (2026-12-01): the new firmware (vendor build 1201b) lets left turns go down to a
# commanded 0.315 m (right-front wheel 0.349 rad). In the air the front wheels turn
# 1.2-1.7 deg more than at the old full lock; this measures the radius the car really
# drives, the number the corner rule, the predictor and the 2-D sim use (corner.py DRIVEN:
# full lock 0.362 m left since 2026-12-02 (0.403 m before), 0.292 m right).
# Radius = rear-axle speed (/odom vx) / yaw rate (/imu/data gyro z, bias from the still
# start), medians over the steady part of each step (from 4 s after the command), the same
# way as tools/real/steer_lag.py.
#
# Run it yourself in an ssh terminal (it waits for Enter). Before running:
#   - car on a flat, smooth floor, a CLEAR area of at least 1.5 m x 1.5 m. Where to put
#     the car is asked at each step: a full-lock circle sweeps about 1.0 m x 1.0 m round a
#     centre 0.36 m (left) / 0.29 m (right) beside the rear axle, so the car goes 0.35 m
#     off the middle away from the turn; a small-turn arc starts from the back corner on
#     the other side (0.4 m back, 0.25 m to the side)
#   - no sticks or tape on the wheels, nothing hanging off the car
#   - only the STM32 USB cable needed; no other ROS program running
#   - stay next to the car
# Limits: 0.1 m/s (max_vx 0.12), each step at most 20 s (small: 8 s; then it stops), whole
# test at most 600 s from the first command (base_node max_run_time), base_node
# cmd_timeout 0.3 s, firmware command timeout about 0.5 s.
# Stop at any time: Enter (ends this step), q + Enter, Ctrl+C, lift the car, or the Motor
# switch OFF.
# Results: ~/r550_floor_turns/<time>/report.txt (radius per step), samples.csv, launch.log.
set -o pipefail

MAX_VX=0.12
V=0.1
RUN_LIMIT=600
MODE="${1:-full}"
case "$MODE" in full|small) ;; *) echo "mode $MODE: full or small"; exit 1 ;; esac
OUT="$HOME/r550_floor_turns/$(date +%Y%m%d_%H%M%S)_$MODE"
mkdir -p "$OUT"

source /opt/ros/jazzy/setup.bash
source "$HOME/racecar_ws/install/setup.bash"

# the same programs orin_auto.sh refuses to start next to. Only their names are printed:
# the full command line of web_teleop_node holds the drive key (code review 2026-12-04)
BUSY="wro2026_base_r550/(feedback_node|base_node|web_teleop_node)|wro2026_lidar_n10p"
BUSY="$BUSY|robot_state_publisher|foxglove_bridge|ekf_node|slam_toolbox|bc_node"
BUSY="$BUSY|wro2026_camera_c70"
if pgrep -f "$BUSY" > /dev/null; then
    echo "有其他 ROS 程式在跑，請先停掉："
    for pid in $(pgrep -f "$BUSY"); do ps -o pid=,comm= -p "$pid"; done
    exit 1
fi

LAUNCH_PID=""
stop_base() {
    if [ -n "$LAUNCH_PID" ]; then
        kill -INT -- "-$LAUNCH_PID" 2>/dev/null
        for _ in $(seq 20); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.25; done
        kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
        LAUNCH_PID=""
    fi
}
trap stop_base EXIT

echo "R550 地面轉圈（$MODE） $(date)" | tee "$OUT/report.txt"
STEP_LIMIT=20
[ "$MODE" = small ] && STEP_LIMIT=8
echo "限制：車速 $V m/s（上限 $MAX_VX）、每步最多 $STEP_LIMIT s、全程最多 $RUN_LIMIT s；停車：Enter（結束這一步）、q + Enter、Ctrl+C、把車拿起來或 Motor 開關 OFF" \
    | tee -a "$OUT/report.txt"
read -r -p "車在平的地上、周圍 1.5 m × 1.5 m 淨空、輪子上沒有棍子、人在車旁？輸入 YES： " a
[ "$a" = YES ] || exit 0

setsid ros2 launch wro2026_base_r550 base.launch.py enable_commands:=true \
    max_vx:="$MAX_VX" max_run_time:="$RUN_LIMIT" > "$OUT/launch.log" 2>&1 < /dev/null &
LAUNCH_PID=$!
echo "（底盤程式啟動中，等 6 秒）"
sleep 6

cat > "$OUT/turns.py" << 'EOF'
"""Drive one circle or arc per step until it ends; radius = odom vx / gyro z."""
import csv
import math
import queue
import statistics
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState, Imu

OUT, V, MODE = sys.argv[1], float(sys.argv[2]), sys.argv[3]
STEP_S = 20.0 if MODE == 'full' else 8.0    # s per step (a 0.37 m circle at 0.1 m/s: 23 s)
SETTLE_S = 4.0          # s from the command to the steady part (speed ramp + steering)
STILL_S = 3.0           # s standing still first: the gyro bias (ZUPT) settles

# (label, commanded radius in m: + left, - right); where to put the car is asked per step
STEPS = [('左打滿（新，半徑 0.315 m）', 0.315),
         ('左打滿（舊的 0.35 m）', 0.35),
         ('右打滿（半徑 0.35 m）', -0.35),
         ('左打滿（新，0.315 m，再一次）', 0.315)]
if MODE == 'small':
    STEPS = [('左小轉彎（半徑 0.75 m）', 0.75), ('右小轉彎（半徑 0.75 m）', -0.75),
             ('左小轉彎（0.75 m，再一次）', 0.75), ('右小轉彎（0.75 m，再一次）', -0.75)]


def where(radius):
    """Where to put the car for this step, so the turn stays in the 1.5 m x 1.5 m."""
    side = '右' if radius > 0 else '左'
    if MODE == 'small':
        return '車放在空地中間往後 0.4 m、往%s 0.25 m，車頭朝前' % side
    return '車放在空地中間往%s 0.35 m，車頭朝前' % side


class Turns(Node):
    def __init__(self):
        super().__init__('floor_turns_test')
        self.vx = self.wz = 0.0
        self.voltage = None
        self.step = 0
        self.phase = 'idle'
        self.odom_vx = None
        self.samples = []       # (t, step, phase, odom vx, gyro z)
        self.lock = threading.Lock()
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20)
        self.create_subscription(Imu, 'imu/data', self._on_imu, 50)
        self.create_subscription(BatteryState, 'battery', self._on_battery, 10)
        self.create_timer(0.05, self._send)

    def _send(self):
        msg = Twist()
        msg.linear.x, msg.angular.z = self.vx, self.wz
        self.pub.publish(msg)

    def _on_odom(self, msg):
        self.odom_vx = msg.twist.twist.linear.x

    def _on_imu(self, msg):
        if self.odom_vx is None:
            return
        with self.lock:
            self.samples.append((time.monotonic(), self.step, self.phase, self.odom_vx,
                                 msg.angular_velocity.z))

    def _on_battery(self, msg):
        self.voltage = msg.voltage

    def command(self, radius):
        self.vx = V
        self.wz = V / radius

    def stop(self):
        self.vx = self.wz = 0.0


lines = queue.Queue()


def read_stdin():
    for line in sys.stdin:
        lines.put(line.strip())
    lines.put('q')


def drain():
    """Drop extra Enters typed ahead; return True if q (or end of input) was among them."""
    quit_seen = False
    while not lines.empty():
        if lines.get_nowait() == 'q':      # always take the line out (no short-circuit)
            quit_seen = True
    return quit_seen


def ask(prompt, timeout=None):
    print(prompt, end=' ', flush=True)
    try:
        return lines.get(timeout=timeout)
    except queue.Empty:
        return None


def measure(node, step, t0, t1):
    """Return (radius m, median vx, median gz, turned deg, n) over the steady window."""
    with node.lock:
        rows = [r for r in node.samples if r[1] == step and r[2] == 'turn']
    turned = 0.0
    for a, b in zip(rows, rows[1:]):
        turned += b[4] * (b[0] - a[0])
    steady = [r for r in rows if t0 + SETTLE_S <= r[0] <= t1]
    if len(steady) < 40:
        return None, None, None, math.degrees(turned), len(steady)
    vx = statistics.median(r[3] for r in steady)
    gz = statistics.median(r[4] for r in steady)
    if abs(gz) < 0.05 or vx < 0.03:          # not turning / not moving (lifted, Motor OFF)
        return None, vx, gz, math.degrees(turned), len(steady)
    return vx / gz, vx, gz, math.degrees(turned), len(steady)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C = KeyboardInterrupt
    node = Turns()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    threading.Thread(target=read_stdin, daemon=True).start()
    report = open(OUT + '/report.txt', 'a')
    results = []
    try:
        print('車子靜止 %.0f s（陀螺儀歸零）…' % STILL_S)
        time.sleep(STILL_S)
        v = node.voltage
        print('電池 %s V' % ('%.2f' % v if v is not None else '讀不到'))
        report.write('battery %s V\n' % v)
        if v is not None and v < 11.0:
            print('電池低於 11.0 V，請先充電。')
            return
        if node.odom_vx is None:
            print('收不到 /odom，底盤程式沒有起來，看 launch.log。')
            return
        i = 0
        while i < len(STEPS):
            label, radius = STEPS[i]
            i += 1
            if drain():
                break
            a = ask('\n第 %d/%d 步：%s，最多 %.0f s。%s，按 Enter 開始（q = 結束）'
                    % (i, len(STEPS), label, STEP_S, where(radius)))
            if a == 'q':
                break
            node.step, node.phase = i, 'turn'
            node.command(radius)
            t0 = time.monotonic()
            print('  轉圈中，按 Enter 可提早結束這一步')
            a = ask('', STEP_S)
            node.stop()
            t1 = time.monotonic()
            node.phase = 'stop'
            time.sleep(1.5)
            r, vx, gz, turned, n = measure(node, i, t0, t1)
            if r is None:
                if vx is None:
                    why = '穩定的資料太少（%d 筆，轉了 %.0f°）' % (n, turned)
                else:
                    why = '車子沒有在轉（速度 %.3f m/s、角速度 %+.3f rad/s）' % (vx, gz)
                line = 'step %d %s: %s，這一步重做' % (i, label, why)
                with node.lock:                 # drop this try's samples before redoing it
                    node.samples = [s for s in node.samples if s[1] != i]
                i -= 1
            else:
                line = ('step %d %s: 半徑 %.3f m（速度 %.3f m/s、角速度 %+.3f rad/s、轉了 %.0f°、%d 筆）'
                        % (i, label, abs(r), vx, gz, turned, n))
                results.append((label, radius, abs(r)))
            print('  ' + line)
            report.write(line + '\n')
            report.flush()
            if a == 'q':
                break
    except KeyboardInterrupt:
        print('\nCtrl+C：停車')
    finally:
        node.stop()
        time.sleep(0.5)
        with node.lock, open(OUT + '/samples.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'step', 'phase', 'odom_vx', 'gyro_z'])
            for row in node.samples:
                w.writerow(['%.3f' % row[0], row[1], row[2], '%.4f' % row[3], '%.4f' % row[4]])
        report.write('summary: ' + '; '.join('%s %.3f m' % (lab, r) for lab, _, r in results) + '\n')
        report.close()
        executor.shutdown()
        spin.join(2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    print('\n結束。')


main()
EOF

python3 "$OUT/turns.py" "$OUT" "$V" "$MODE"
stop_base
echo "RESULT_DIR=$OUT" | tee -a "$OUT/report.txt"
