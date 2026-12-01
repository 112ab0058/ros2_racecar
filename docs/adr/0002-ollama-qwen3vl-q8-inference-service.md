# ADR-0002: Out-of-Process Ollama (`qwen3-vl:2b-instruct-q8_0`) Inference Service

- **Status**: Accepted
- **Date**: 2026-11-29 (Updated: 2026-12-01)

## Context

Running `Qwen3-VL-2B` inside a Python ROS 2 node via `transformers` (BF16) consumes excessive memory for an 8GB unified-memory Jetson Orin Nano and couples model loading lifecycle to ROS node restarts. Compiling `llama.cpp` (`llama-server`) from source with `sm_87` CUDA support is viable for later optimization, but slows initial bring-up because no official prebuilt `arm64` CUDA binaries exist.

At the same time, operators on the 8GB Orin sometimes run memory-intensive tasks (such as `orin_train.sh` or other tools) and need a way to reclaim VRAM/unified memory held by Ollama without stopping the ROS node or editing systemd configuration.

## Decision

1. Run inference out-of-process in **Ollama** using the official quantized model `qwen3-vl:2b-instruct-q8_0`.
2. Decouple Ollama's lifecycle from ROS 2:
   - In local simulation, Ollama runs as a dedicated `ollama` service in `docker-compose.yml` (`ollama serve`), mounting `${HOME}/.ollama` at `/models/ollama`.
   - On native Jetson Orin Nano, Ollama runs as an independent `systemd` service.
   - ROS launch files never start or stop Ollama.
3. Keep `OLLAMA_CONTEXT_LENGTH=4096` and `OLLAMA_KEEP_ALIVE=-1` to bound unified memory usage while keeping model weights resident across normal **Pause Inference** toggles (pausing stops scheduling only and leaves residency intact so resuming is instant).
4. Provide an explicit **Unload Model** (「卸載模型」) button in the Gradio web UI so operators can free Orin unified memory on demand: clicking it first sets the ROS parameter `paused:=true` (preventing subsequent scheduler ticks from reloading the model) and then sends `POST /api/generate` with `{"model": <current_model>, "keep_alive": 0}` to Ollama.

## Consequences

- **Positive**: Fast initial bring-up on both WSL2 and JetPack 7.2, resilient ROS node restarts without reloading model weights, instant pause/resume residency under `OLLAMA_KEEP_ALIVE=-1`, and explicit on-demand unified memory release via the Gradio UI.
- **Negative**: Requires the Ollama daemon to be running separately; if not yet ready, the ROS node must handle connection errors gracefully and retry on later ticks, and unloading is specific to Ollama's `/api/generate` endpoint (non-Ollama OpenAI-compatible servers may reject `/api/generate`, in which case `paused` still stays `true` and the node reports the error without crashing).
