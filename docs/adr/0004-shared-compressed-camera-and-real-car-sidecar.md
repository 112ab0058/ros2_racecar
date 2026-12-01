# ADR-0004: Shared Compressed Camera Topic and Read-Only Real-Car Sidecar Integration

- **Status**: Accepted
- **Date**: 2026-12-01

## Context

`ros2_racecar` operates a physical WRO 2026 R550 car on Jetson Orin Nano 8GB (`wro2026_base_r550`, `wro2026_camera_c70`, `wro2026_lidar_n10p`, `wro2026_imitation`, `wro2026_bringup`, and `tools/real/orin_auto.sh`). Integrating `qwen3vl_ros` onto the real car must guarantee zero interference with the motor control loop, emergency dead-man switch, camera wall detection, or rosbag/map recording, even if Ollama is offline or `qwen3vl_ros` is not built or installed.

## Decision

1. **Read-only parallel sidecar boundary**: `qwen3vl_ros` operates strictly as a passive, read-only observer. `vlm_node` never publishes `/cmd_vel`, never subscribes to or alters `bc_node` / `web_teleop_node` control topics, and never enters the autonomous driving or safety-stop control loop.
2. **Shared `/camera/image/compressed` (`sensor_msgs/CompressedImage`) contract**:
   - Replace `usb_cam` + `sensor_msgs/Image` (`/image_raw`) + `cv_bridge` with a shared `sensor_msgs/CompressedImage` topic on `/camera/image/compressed`.
   - On the real car, `wro2026_camera_c70` `wall_node` already captures from `/dev/video0` and publishes JPEG frames on `/camera/image/compressed` when `image_rate > 0`. `wall.launch.py` exposes an optional `image_rate` launch argument (empty by default so `config/c70_wall.yaml`'s `image_rate: 0.0` remains unchanged unless explicitly overridden, e.g., `image_rate:=5.0` for standalone VLM testing).
   - In local simulation, `mock_camera` publishes `sensor_msgs/CompressedImage` directly on `/camera/image/compressed` so simulated and real-car VLM pipelines share an identical ROS topic and message contract.
3. **Soft background sidecar launch in `orin_auto.sh` & mcap recording**:
   - `orin_auto.sh` keeps `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and checks whether `qwen3vl_ros` is installed and not already running. If available, it softly launches `vlm_node` in the background with `image_topic:=/camera/image/compressed` and `paused:=true` (logging to `$OUT/vlm.log` and stopping it in `finish()`).
   - Keeping `paused:=true` at drive startup avoids competing for Orin GPU/unified memory during autonomous runs unless an operator explicitly enables inference; `vlm_node` absence or unexpected exit is completely non-fatal to driving, SLAM, and map saving, and `qwen3vl_ros` is excluded from `orin_auto.sh`'s `BUSY` pre-flight check so a standalone VLM instance never blocks driving.
   - `wro2026_bringup/launch/drive_map.launch.py` includes `/qwen3vl/result` in `BAG_TOPICS` so any VLM outputs emitted during a run are captured alongside sensor and control topics in the MCAP bag.
4. **Separate Gradio port (`:7860`) initially**:
   - Keep the Gradio live monitor on `:7860` separate from the Orin launcher page (`:8443`, `orin_launcher.py`) and the phone driving page (`:8080`, `web_teleop_node`) during this initial integration. Future web UI unification is tracked in GitHub Issue #3.

## Consequences

- **Positive**: Autonomous driving safety, `wall_node` camera ownership (`/dev/video0` single-reader constraint), and existing `c70_wall.yaml` defaults remain 100% untouched. The real car and simulation use the exact same `/camera/image/compressed` interface, and VLM results are automatically recorded in field MCAP bags when active.
- **Negative**: Operators wishing to view or control VLM during a field run open `:7860` separately from `:8443`/`:8080` until GitHub Issue #3 unifies the web surfaces, and VLM inference during `orin_auto.sh` requires unpausing via the Gradio UI or `ros2 param set /vlm_node paused false` because it starts `paused:=true` by default.
