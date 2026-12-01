# ADR-0001: Containers Simulate Native Jetson Orin Nano 8GB Deployment

- **Status**: Accepted
- **Date**: 2026-11-29 (Updated: 2026-12-01)

## Context

The project originally assumed container-based deployment on Jetson Thor SBSA (`--profile jetson`). The actual target hardware is an **NVIDIA Jetson Orin Nano 8GB** running **JetPack 7.2 / L4T R39.2** (Ubuntu 24.04, CUDA 13.2.1), where production packages will be installed **natively** on the device rather than deployed as containers. Local development happens on a WSL2 `amd64` workstation.

In the real-car workspace (`ros2_racecar`), `wro2026_*` packages (such as Gazebo simulation and Nav2) have dependencies outside the VLM container image, while camera streaming is already handled by `wro2026_camera_c70` (`wall_node`) publishing `sensor_msgs/CompressedImage` rather than `usb_cam` + `cv_bridge`.

## Decision

1. Containers (`dev` and `runtime` targets built from `nvidia/cuda:13.2.1-cudnn-runtime-ubuntu24.04`) exist strictly to simulate the JetPack 7.2 Ubuntu 24.04 + CUDA 13.2.1 environment locally and verify minimal production dependencies.
2. Remove the `--profile jetson` distinction from `docker-compose.yml` so `runtime` acts as a local minimal-environment verification target. Mount only `./src/qwen3vl_interfaces` and `./src/qwen3vl_ros` in isolation into `/workspace/ws/src/` (keeping container `build/`, `install/`, and `log/` inside the container and out of the host repo root, and preventing `colcon build` inside the VLM container from building unrelated `wro2026_*` packages).
3. Strip unused in-process inference frameworks (`torch`, `torchvision`, `transformers`, `accelerate`, `qwen-vl-utils`) and remove `ros-jazzy-usb-cam`, `ros-jazzy-cv-bridge`, and `ros-jazzy-vision-opencv` from `Dockerfile` and `src/qwen3vl_ros/package.xml`, so `runtime` mirrors only what is needed (`ros-jazzy-ros-base`, `ros-jazzy-image-transport`, `ros-jazzy-image-transport-plugins`, `ros-jazzy-rmw-fastrtps-cpp`, `ros-jazzy-rmw-cyclonedds-cpp`, `python3-opencv`, `ollama`, and `/opt/venv` with `openai`, `pillow`, `gradio`).
4. Use system `python3-opencv` (for `mock_camera` media encoding) and `Pillow` (for `CompressedImage` decoding in `vlm_node`) alongside `/opt/venv` (`--system-site-packages`, `openai`, `pillow`, `gradio`, with `PYTHONPATH` bridging to `/opt/venv/lib/python3.12/site-packages`), eliminating the `numpy<2` `cv_bridge` ABI dependency entirely.

## Consequences

- **Positive**: Container disk footprint shrinks significantly, builds are faster, every package in `runtime` maps 1:1 to a native installation step on JetPack 7.2, isolated `/workspace/ws/src/` mounts keep the host repo clean, and removing `cv_bridge` avoids NumPy 1.x ABI coupling.
- **Negative**: Developers cannot import `torch`, `transformers`, or `cv_bridge` inside the container; inference must run out-of-process via Ollama and image transport uses `sensor_msgs/CompressedImage`.
