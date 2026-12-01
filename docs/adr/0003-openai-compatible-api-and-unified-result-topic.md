# ADR-0003: OpenAI-Compatible API Seam and Unified Non-Periodic `/qwen3vl/result` Topic

- **Status**: Accepted
- **Date**: 2026-11-29 (Updated: 2026-12-01)

## Context

The VLM pipeline must stay easy to migrate from Ollama to `llama-server` (`llama.cpp`) or vLLM later, and downstream ROS consumers plus `ros2 bag` recordings need each inference result reliably paired with the exact frame, prompt, language, and timing metadata without fragile cross-topic timestamp joins.

Additionally, the input stream comes directly as `sensor_msgs/CompressedImage` on `/camera/image/compressed` (shared with `wro2026_camera_c70` on the real car and `mock_camera` in simulation), removing `/image_raw` and `cv_bridge`.

## Decision

1. **Inference & lifecycle seam**: The ROS 2 VLM node communicates with the inference backend over the OpenAI-compatible `POST /v1/chat/completions` endpoint (default `http://127.0.0.1:11434/v1`), sending the preprocessed JPEG frame (`<=640` px longest side, JPEG quality `85`) as a `data:image/jpeg;base64,...` `image_url` and the requested output language via system prompt. In addition, `POST /api/generate` (resolved by stripping trailing `/v1` from `api_base_url`) is used strictly for optional Ollama model unloading (`{"model": ..., "keep_alive": 0}`) triggered from the Gradio UI.
2. **Compressed input & unified output topic**: Subscribe to `sensor_msgs/CompressedImage` on `/camera/image/compressed` (decoded directly with Pillow without `/image_raw` or `cv_bridge`), and publish a single custom message `qwen3vl_interfaces/msg/InferenceResult` on `/qwen3vl/result` containing `header`, `prompt`, `language`, `model`, `text`, `latency`, and `image` (`sensor_msgs/CompressedImage`), removing any separate `/qwen3vl/inferred_image/compressed` topic.
3. **Non-periodic emission contract**: `/qwen3vl/result` is published only upon successful inference completion. Ticks skipped due to an in-flight inference, paused state, missing or corrupt camera frames, or backend failures emit nothing.

## Consequences

- **Positive**: Switching inference servers requires only changing ROS parameters (`api_base_url`, `model`), `ros2 bag record /qwen3vl/result` captures self-contained records in one topic, tests can swap Ollama for a fake HTTP server at the ROS + HTTP boundary, and `CompressedImage` input eliminates `cv_bridge` and raw-image bandwidth overhead.
- **Negative**: Standard image viewers such as `rqt_image_view` cannot directly render the embedded `image` field inside `InferenceResult`; live viewing is provided by the Gradio web UI instead. Also, the optional `/api/generate` unload action assumes an Ollama origin when invoked.
