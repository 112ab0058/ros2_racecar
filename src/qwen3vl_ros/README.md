# qwen3vl_ros（ROS 2 Jazzy Qwen3-VL 視覺語言旁路套件）

## 1. 套件概況與架構設計

`qwen3vl_ros` 為針對 **NVIDIA Jetson Orin Nano 8GB（JetPack 7.2 / Ubuntu 24.04）** 原生部署與 **WSL2 Docker 精簡模擬** 所設計的視覺語言推論套件。節點訂閱壓縮影像話題 `/camera/image/compressed`（`sensor_msgs/CompressedImage`），採單幀緩衝與 Pillow 解碼／前處理（最長邊 `<= 640 px`、JPEG 品質 `85`，無 `cv_bridge` 相依），呼叫獨立運行的 **Ollama**（`qwen3-vl:2b-instruct-q8_0`）進行推論，同時提供 119 語種雙語 **Gradio** 即時監控介面（`:7860`），並於每次推論成功後發佈統一結果訊息 `/qwen3vl/result`（`qwen3vl_interfaces/msg/InferenceResult`）。

> **純唯讀平行旁路邊界**：在實車系統中，`qwen3vl_ros` 只訂閱影像並輸出 `/qwen3vl/result`；**絕不發佈 `/cmd_vel`**，也不介入 `bc_node`、`scan_memory_node` 或 `web_teleop_node` 的控制迴路與安全停車機制。

| 項目 | 本機開發與模擬（WSL2 `amd64`） | 目標實機部署（Jetson Orin Nano 8GB） |
| --- | --- | --- |
| 執行環境 | 根目錄 `docker compose`（`ollama` + `dev` / `runtime`） | Orin 原生系統安裝（`~/racecar_ws`，不跑容器） |
| 影像來源 | `mock_camera`（合成畫面或循環圖片／影片） | `wro2026_camera_c70` `wall_node`（共用 `/dev/video0`） |
| 影像話題與型別 | `/camera/image/compressed`（`sensor_msgs/CompressedImage`） | `/camera/image/compressed`（`sensor_msgs/CompressedImage`） |
| 推論服務 | 獨立 `ollama` Compose 服務（`:11434`） | 獨立 `ollama` `systemd` 服務（`:11434`） |
| 網頁監控介面 | Gradio `http://localhost:7860` | Gradio `http://<orin-ip>:7860`（與 `:8443`/`:8080` 分離） |

```mermaid
flowchart LR
    cam["影像來源 (mock_camera 模擬 / wro2026_camera_c70 wall_node 實車)"] -->|"/camera/image/compressed (sensor_msgs/CompressedImage)"| vlm["vlm_node (單幀緩衝 / Pillow <=640px JPEG / 動態排程 / 純唯讀旁路)"]
    vlm <-->|"POST /v1/chat/completions & 選用 POST /api/generate 卸載 (:11434)"| ollama["獨立 Ollama 服務 (qwen3-vl:2b-instruct-q8_0)"]
    vlm <-->|"雙向 ROS 2 參數同步、暫停／卸載模型 (:7860)"| ui["Gradio Web UI (繁中/EN 介面、119 語種、歷史紀錄)"]
    vlm -->|"/qwen3vl/result (qwen3vl_interfaces/msg/InferenceResult)"| bag["下游 ROS 2 節點 / ros2 bag record (MCAP)"]
```

---

## 2. 本機 Docker 模擬與開發（專案根目錄 `docker-compose.yml`）

專案根目錄的 `docker-compose.yml` 僅將 `./src/qwen3vl_interfaces` 與 `./src/qwen3vl_ros` **隔離掛載**至容器內 `/workspace/ws/src/`：
- 不會在主機專案根目錄產生 `build/`、`install/`、`log/`。
- 容器內 `colcon build` 只會編譯 `qwen3vl_interfaces` 與 `qwen3vl_ros`，不會誤編需要 Gazebo 或 Nav2 的 `wro2026_*` 套件。

### 啟動步驟

1. 若本機尚未安裝 Docker 與 NVIDIA Container Toolkit，先於專案根目錄執行一次：
   ```bash
   sudo bash tools/vlm/setup-host-docker.sh
   newgrp docker
   ```
2. 啟動獨立 `ollama` 服務並拉取量化模型（模型快取於主機 `${HOME}/.ollama`）：
   ```bash
   mkdir -p ~/.ollama
   docker compose up -d ollama
   docker compose exec ollama ollama pull qwen3-vl:2b-instruct-q8_0
   ```
3. 啟動 `dev` 容器（若要驗證最精簡的生產執行環境相依，可改用 `runtime` 服務），進入隔離工作區 `/workspace/ws` 編譯並以 `mock_camera` 啟動完整管線：
   ```bash
   docker compose up -d dev
   docker compose exec dev bash -lc "cd /workspace/ws && colcon build && source install/setup.bash && ros2 launch qwen3vl_ros qwen3vl.launch.py use_mock_camera:=true"
   ```
   - `mock_camera` 預設以 `sensor_msgs/CompressedImage` 發佈 JPEG 影像至 `/camera/image/compressed`（可透過 `media_path:=...` 循環播放測試圖片或影片，未指定時自動產生含即時 UTC 時間戳記與幀號的合成畫面）。

### 本機檢視與測試

- **檢查容器與 Ollama 模型駐留狀態**（主機端）：
  ```bash
  docker compose ps
  curl -s http://127.0.0.1:11434/api/ps
  docker compose logs -f ollama
  ```
- **開啟 Gradio 即時監控網頁**：
  瀏覽 `http://localhost:7860`（由 `GRADIO_SERVER_PORT` 控制），可即時查看最新推論影像、描述文字、延遲、管線狀態（`active`、`paused`、`busy`、`waiting_for_frame`、`backend_error`）與最新 50 筆歷史紀錄，並切換分頁介面語言（繁體中文／English）、搜尋 119 種輸出語言、調整 Prompt／推論間隔、勾選暫停或卸載模型。
- **檢查 ROS 2 話題、參數與錄製**（另開終端機執行 `docker compose exec dev bash`）：
  ```bash
  ros2 node list
  ros2 topic list
  ros2 topic hz /camera/image/compressed
  ros2 topic echo /qwen3vl/result --no-arr
  ros2 param list /vlm_node
  ros2 param get /vlm_node language
  ros2 param set /vlm_node interval 3.0
  ros2 param set /vlm_node paused true
  ros2 bag record /qwen3vl/result
  ```
- **執行單元與整合測試**（於 `dev` 或 `runtime` 容器內 `/workspace/ws`）：
  ```bash
  cd /workspace/ws
  colcon test --packages-select qwen3vl_interfaces qwen3vl_ros --event-handlers console_direct+
  colcon test-result --verbose
  ```

---

## 3. 實車 Orin 原生環境安裝與部署

> 實車（Jetson Orin Nano 8GB）採**原生系統安裝**（不使用 Docker 容器），工作區位於 `~/racecar_ws`。

### 3.1 一次性環境安裝（`tools/real/orin_setup_vlm.sh`）

1. 先將程式與腳本同步至 Orin 的 `~/racecar_ws`（二選一）：
   - **Windows 打包推送（預設）**：在 Windows 執行 `tools\real\deploy.cmd`（或 `bash tools/real/deploy.sh`），透過 `orin_build.sh` 同步實車／VLM 套件與 `tools/real/orin_*.sh` 至 `~/racecar_ws` 並編譯（`/opt/venv` 存在時會自動掛入 `PYTHONPATH`）。
   - **Orin 端直接 Git 拉取建置**（在 **Orin** 上執行，獨立存放於 `~/ros2_racecar_git`，勿與 `~/racecar_ws` 或 `~/ros2_ws` 重疊）：
     ```bash
     # 初次抓取倉庫並抽出 9 個實車／VLM 套件至 ~/racecar_ws 編譯（排除 wro2026_sim）
     git clone -b real/r550-vlm https://github.com/112ab0058/ros2_racecar.git ~/ros2_racecar_git
     bash ~/ros2_racecar_git/tools/real/orin_git_build.sh

     # 之後在 Orin 上拉取更新並重新抽出編譯：
     bash ~/ros2_racecar_git/tools/real/orin_git_build.sh --pull
     ```
2. 在 Orin 上執行一次性 VLM 原生環境安裝腳本（需明確帶入 `CONFIRM_VLM_SETUP=YES`）：
   ```bash
   CONFIRM_VLM_SETUP=YES bash ~/racecar_ws/tools/orin_setup_vlm.sh
   ```
   （Repo 原始檔位置：`tools/real/orin_setup_vlm.sh`。）該腳本會依序確認／安裝系統相依（如 `python3-venv`、`python3-opencv` 等，無 `cv_bridge` 與 `usb_cam`）、設定 `OLLAMA_CONTEXT_LENGTH=4096` 與 `OLLAMA_KEEP_ALIVE=-1` 的 Ollama `systemd` 服務、拉取預設模型 `qwen3.5:0.8b`，並建立 `--system-site-packages` 的 `/opt/venv`（安裝 `openai`、`pillow`、`gradio`）。
3. 安裝完成後重新執行一次 `deploy.cmd` 或在 Orin 執行 `bash ~/ros2_racecar_git/tools/real/orin_git_build.sh`（讓 `colcon build` 吃到 `/opt/venv`），確認 `qwen3vl_interfaces` 與 `qwen3vl_ros` 建置成功。

### 3.2 實車兩種使用情境

#### 情境 A：單獨實車唯讀相機測試（不動馬達）

實車由 `wro2026_camera_c70` 的 `wall_node` 獨佔開啟 `/dev/video0`。由於 `c70_wall.yaml` 預設 `image_rate: 0.0`（避免平時佔用頻寬），單獨測試時請於啟動 `wall.launch.py` 時指定 `image_rate:=5.0` 以發佈 `/camera/image/compressed`，再關閉模擬相機啟動 `qwen3vl.launch.py`：

```bash
# 終端機 1：啟動唯讀 C70 相機節點並以 5 Hz 發佈 /camera/image/compressed
source /opt/ros/jazzy/setup.bash
source ~/racecar_ws/install/setup.bash
ros2 launch wro2026_camera_c70 wall.launch.py image_rate:=5.0

# 終端機 2：啟動 VLM 節點與 Gradio（use_mock_camera:=false）
source /opt/ros/jazzy/setup.bash
source ~/racecar_ws/install/setup.bash
export PYTHONPATH="/opt/venv/lib/python3.12/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
ros2 launch qwen3vl_ros qwen3vl.launch.py use_mock_camera:=false
```

若不傳 `image_rate` 參數（例如直接執行 `ros2 launch wro2026_camera_c70 wall.launch.py`），則會完全沿用 `c70_wall.yaml` 預設的 `image_rate: 0.0`。
- 預設 `timeout` 為 180 秒（3 分鐘）：Orin Nano 實測冷載入到模型常駐約 133 秒、第一發成功 65 秒，30 秒會在載入完成前中止並反覆 timeout（穩態推論約 4–13 秒）。
- 預設模型為 `qwen3.5:0.8b`（thinking 由 client 自動關閉）；切換用 `ros2 param set /vlm_node model <name>`（下一發生效，首次載入由 180 秒 timeout 涵蓋）或啟動參數 `model:=<name>`，切換後建議卸載舊模型，避免雙常駐吃滿記憶體。

#### 情境 B：隨 `orin_auto.sh` 自動駕駛軟性旁路啟動

使用 `tools/real/orin_auto.sh`（或手機啟動頁觸發自動駕駛）時：
- `orin_auto.sh` 會以 `-p image_rate:=5.0` 啟動 `wall_node` 發佈 `/camera/image/compressed`。
- 若系統已編譯 `qwen3vl_ros` 且目前沒有執行中的 `qwen3vl_ros` 程序，`orin_auto.sh` 會在背景**軟性啟動** `vlm_node`：
  - 預設帶入 `-p image_topic:=/camera/image/compressed -p paused:=true`（避免開車一開始就佔用 Orin GPU／統一記憶體進行推論）。
  - 繼承 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 與 `/opt/venv` 的 `PYTHONPATH`，日誌寫入 `$OUT/vlm.log`，結束時由 `finish()` 一併停止。
  - 若 `qwen3vl_ros` 未安裝、Ollama 尚未啟動或 `vlm_node` 異常退出，**完全不會影響或中斷主駕駛迴圈與存圖**；`orin_auto.sh` 的開跑前 `BUSY` 檢查也不包含 `qwen3vl_ros`。
- `wro2026_bringup/launch/drive_map.launch.py` 已將 `/qwen3vl/result` 加入 `BAG_TOPICS`，因此當操作者在行程中透過 Gradio 或 ROS 參數恢復推論時，所有推論結果與當下影像會自動錄入該趟的 MCAP rosbag（`$OUT/bag/`）。
- 若要從 SSH 終端機檢查話題或取消暫停，需設定相同的本地探索範圍：
  ```bash
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  ros2 param set /vlm_node paused false
  ```
- Gradio 監控網頁目前維持在獨立埠號 `:7860`（與手機啟動頁 `:8443` 及駕駛頁 `:8080` 分離；未來網頁介面整合追蹤於 GitHub Issue #3）。

---

## 4. 「暫停推論」與「卸載模型」差異說明

為了兼顧「快速暫停／恢復」與「Orin 8GB 統一記憶體手動釋放」，Gradio 介面提供兩個行為明確區分的控制項：

- **「暫停推論（Pause Inference）」勾選框**：
  - 勾選後只會把 ROS 參數 `paused` 設為 `true`、停止後續推論排程 timer（同時按下「套用設定 / Apply Controls」生效）。
  - **不會**向 Ollama 發送卸載請求；由於環境設定了 `OLLAMA_KEEP_ALIVE=-1`，模型權重仍會常駐記憶體中，取消勾選後可立即恢復推論，無需重新載入模型。
- **「卸載模型（Unload Model）」按鈕**：
  - 點擊時會先自動將 ROS 參數 `paused` 設為 `true`（同步更新介面上的暫停勾選框並停止排程，避免下一個 timer tick 又把模型載回記憶體），接著由 `OpenAIVLMClient` 向 `<origin>/api/generate`（將 `api_base_url` 結尾 `/v1` 去除後組合）送出 `POST {"model": <當前模型>, "keep_alive": 0}`，明確要求 Ollama 釋放 GPU／統一記憶體（適合在要執行 `orin_train.sh` 等高記憶體任務前使用）。
  - 結果會顯示於設定狀態欄（Control Feedback）；若後端為不支援 `/api/generate` 的 OpenAI 相容伺服器或 Ollama 暫時無法連線，仍會安全回報錯誤訊息並維持 `paused=true`，不會讓節點崩潰。

---

## 5. 相關文件

- Qwen3-VL 119 種支援語言清單與系統提示詞轉換規則：[docs/real/qwen3vl-supported-languages.md](../../docs/real/qwen3vl-supported-languages.md)
- 架構決策紀錄（ADR-0001～0004）：[docs/adr/](../../docs/adr/)
  - [ADR-0001：容器模擬 Jetson Orin Nano 原生部署](../../docs/adr/0001-containers-simulate-native-orin-deployment.md)
  - [ADR-0002：獨立 Ollama 推論服務與卸載控制](../../docs/adr/0002-ollama-qwen3vl-q8-inference-service.md)
  - [ADR-0003：OpenAI 相容 API 邊界與統一 `/qwen3vl/result` 話題](../../docs/adr/0003-openai-compatible-api-and-unified-result-topic.md)
  - [ADR-0004：共用 `/camera/image/compressed` 與實車唯讀旁路整合](../../docs/adr/0004-shared-compressed-camera-and-real-car-sidecar.md)
- 實車操作手冊：[docs/real/RUNBOOK.md](../../docs/real/RUNBOOK.md)
