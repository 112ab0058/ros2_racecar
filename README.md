# 多感測器融合感知與智慧決策系統

NTUT capstone project: a ROS 2 autonomous car on a **WHEELTEC R550 mini akm** (Ackermann steering, STM32 C30D controller, LSLIDAR N10P, WHEELTEC C70 camera) with a **Jetson Orin Nano** (Ubuntu 24.04, ROS 2 Jazzy). Due mid-November 2026.

- Current status: [docs/STATUS.md](docs/STATUS.md) (Traditional Chinese)
- Scope, architecture and plan: [docs/research/PROJECT_PLAN.md](docs/research/PROJECT_PLAN.md)
- Document index: [docs/README.md](docs/README.md)
- Rules for AI assistants: [CLAUDE.md](CLAUDE.md)

## Packages

| Package | What |
|---|---|
| `src/wro2026_base_r550` | R550 chassis: STM32 serial protocol (checked against the official WHEELTEC document and on the car), read-only feedback node (`/odom`, `/imu/data`, `/battery`), `listen` tool |
| `src/wro2026_lidar_n10p` | LSLIDAR N10P lidar driver in pure Python (read only, `/scan`); protocol taken from the official LSLIDAR driver |
| `src/wro2026_description` | URDF: measured sensor positions (TF tree under `base_link` = rear axle centre), `robot_state_publisher` launch |
| `src/wro2026_bringup` | `sensors.launch.py`: all read-only nodes in one terminal (chassis feedback, lidar, URDF, read-only Foxglove bridge) |
| `src/wro2026_camera_c70` | WHEELTEC C70 camera: calibration + read-only `wall_node` (`/camera/wall_scan`, optional `/camera/image/compressed`) |
| `src/wro2026_imitation` | Corner rule (`corner.py`), rule-start handover (`rule_start.py`), and imitation learning (`bc_node`) |
| `src/qwen3vl_interfaces` / `src/qwen3vl_ros` | Read-only parallel Qwen3-VL sidecar subscribing `/camera/image/compressed`, publishing `/qwen3vl/result`, serving Gradio UI (`:7860`) |
| `src/wro2026_sim` | Finished Gazebo simulation line (2026-05 to 2026-07), kept as reference only (never deployed to Orin) |

Deploy to the Orin from Windows with `tools\real\deploy.cmd` or directly on Orin with `tools/real/orin_git_build.sh` (see below and [docs/real/RUNBOOK.md](docs/real/RUNBOOK.md)).

The earlier transitional car (Waveshare WAVE ROVER) and its packages were removed on 2026-10-16; they remain in the git history.

---

## 實車部署與建置（二選一）

以下兩種部署方式皆可將 9 個實車與 VLM 套件建置至 Orin 的 `~/racecar_ws`（不含 `wro2026_sim`）。

### 方式一：Orin 本機 Git 抽出建置（`orin_git_build.sh`）

**前置條件**：Orin 已連網且可存取 GitHub；獨立倉庫路徑（如 `~/ros2_racecar_git`）不得與 `~/racecar_ws` 或 `~/ros2_ws` 重疊。

1. **初次建立倉庫並建置（Orin）**
   ```bash
   git clone -b real/r550-vlm https://github.com/112ab0058/ros2_racecar.git ~/ros2_racecar_git
   bash ~/ros2_racecar_git/tools/real/orin_git_build.sh
   ```
   - **說明**：從本機 Git 倉庫抽出 9 個實車／VLM 套件並呼叫 `orin_build.sh` 編譯。
   - **系統改變**：建立 `~/ros2_racecar_git`；清除並重建 `~/racecar_ws/src/<pkg>`、`build/<pkg>`、`install/<pkg>`；同步腳本至 `~/racecar_ws/tools/`；寫入版本紀錄 `~/racecar_ws/DEPLOYED_COMMIT`。

2. **後續拉取更新並重建（Orin）**
   ```bash
   bash ~/ros2_racecar_git/tools/real/orin_git_build.sh --pull
   ```
   - **說明**：先執行 `git pull --ff-only`，再重新抽出套件與編譯（加 `--stage-only` 可僅抽出不執行 `colcon build`）。
   - **系統改變**：更新 `~/ros2_racecar_git`、重建 `~/racecar_ws` 內對應套件與 `~/racecar_ws/tools/`、更新 `~/racecar_ws/DEPLOYED_COMMIT`。

### 方式二：Windows 打包推送部署（`deploy.cmd`）

**前置條件**：Windows 與 Orin 在同一區網（預設 `user2@192.168.0.15`；場地 NetBird 改用 WSL `ORIN=user2@100.73.223.57 bash tools/real/deploy.sh`）、Orin 上目前沒有趟次在跑、Windows 工作目錄無未提交衝突。

```powershell
# [Windows]
tools\real\deploy.cmd
```
- **說明**：先在 Windows 執行 `git pull --ff-only`，將實車／VLM 套件與 `tools/real/` 以 `tar` 經 SSH 送往 Orin，再自動執行 `orin_build.sh`。
- **系統改變**：更新 Windows 本機倉庫；覆蓋並重建 Orin 的 `~/racecar_ws/src/<pkg>`、`build/<pkg>`、`install/<pkg>` 與 `~/racecar_ws/tools/`（若 `/opt/venv` 存在會自動掛入 `PYTHONPATH`）。

### 一次性 VLM 原生環境安裝（Orin，需使用 VLM 時執行一次）

**前置條件**：已完成上述任一部署（`~/racecar_ws/tools/orin_setup_vlm.sh` 已存在）、Orin 可連網、使用者具有 `sudo` 權限。

```bash
# [Orin]
CONFIRM_VLM_SETUP=YES bash ~/racecar_ws/tools/orin_setup_vlm.sh
```
- **說明**：檢查系統套件相依（缺少的 `apt` 套件僅列出請人工確認，不自動安裝）、安裝並設定 Ollama 服務、拉取量化模型並建立 Python 虛擬環境。
- **系統改變**：安裝 `ollama` 並寫入 `/etc/systemd/system/ollama.service.d/override.conf`（`OLLAMA_CONTEXT_LENGTH=4096`、`OLLAMA_KEEP_ALIVE=-1`）；下載 `qwen3-vl:2b-instruct-q8_0`；建立 `/etc/pip-constraints.txt`（`numpy<2`）與 `/opt/venv`（安裝 `openai`、`pillow`、`gradio`）。完成後請重跑一次部署建置。

---

## 實車最終啟動（完整自主駕駛＋VLM 旁路）

### 啟動前置條件

1. **硬體與開機順序**：
   - 紅色 Motor 開關先放 **OFF** → 打開黑色車子電源開關，**10 秒內不可碰車**（STM32 於第 10 秒取 IMU 零點）→ 插上 Orin DC 供電。
   - STM32 串口、N10P 光達串口、C70 相機 USB 皆已接妥；線材固定且低於光達掃描面（線材動過需先重新量測遮罩）。
   - 電池電壓 **>= 11.0 V**（低於 11.0 V 啟動頁會拒絕啟動）。
2. **系統與通訊環境**：
   - Orin 已啟用 `sudo loginctl enable-linger user2`（避免 SSH 登出 10 秒後系統刪除 DDS 共享記憶體造成全 topic 停擺）。
   - Orin 上無其他佔用串口或 `/dev/video0` 的實車 ROS 程式在執行。
   - 操作手機／電腦已連上與 Orin 相同的 Wi-Fi、手機熱點或 NetBird。
   - 若要啟用 VLM 推論：`ollama` systemd 服務運作中、已拉取 `qwen3-vl:2b-instruct-q8_0`、`/opt/venv` 已安裝完成。
3. **場地與安全**：
   - 整台車置於直道內且車頭朝向行進方向，周圍淨空，手可隨時放開手機「自動」鍵或切斷紅色 Motor 開關。

### 啟動方式一：手機啟動頁（預設，由開機服務提供）

瀏覽器開啟 `https://<orin-ip>:8443/?k=<launcher_token>`（金鑰位於 Orin `~/.r550_web/launcher_token`），選擇駕駛模式（規則／網路）後按 **「開始」**，再點選頁面上出現的 **「打開駕駛頁」** 進入 `:8080` 按住 **「自動」** 行駛。

- **說明**：由開機自啟的 `r550-launcher` systemd 服務呼叫 `orin_auto.sh`（速度固定 `0.10 m/s`、限時 `180 s`）。
- **系統改變**：依序啟動底盤指令端、光達、EKF、`wall_heading_node`、`slam_toolbox`、Foxglove（`:8765`）、MCAP rosbag 錄影（含 `/qwen3vl/result`）、C70 相機（`5 Hz`）、掃描記憶、`bc_node`、手機駕駛頁（`:8080`），並在背景以 `paused:=true` 軟性啟動 `vlm_node`（`:7860`）；所有輸出與日誌寫入 `~/r550_map/<時間>_auto/`（含 `vlm.log`、`bag/`、地圖）。按 **「停止」** 會存檔並結束全部節點。

### 啟動方式二：Orin SSH 終端啟動（`orin_auto.sh`）

```bash
# [Orin]
CONFIRM=YES bash ~/racecar_ws/tools/orin_auto.sh [direction] [speed] [seconds] [corner_ahead] [timing] [laps] [policy]
# 範例（預設：auto 0.1 180 0.15 predict 3 corner）：
CONFIRM=YES bash ~/racecar_ws/tools/orin_auto.sh
```
- **說明**：手動以參數啟動完整自主駕駛與 VLM 軟性旁路；馬達僅在開啟 `:8080` 手機駕駛頁並按住 **「自動」** 時轉動。
- **系統改變**：與手機啟動頁相同，建立 `~/r550_map/<時間>_auto/` 並更新軟連結 `~/r550_map/latest`；強制設定 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`；背景啟動 `vlm_node`（預設 `paused:=true`，未裝相依或異常退出僅寫入 `vlm.log`，不中斷駕駛與存圖）。

### 行程中開啟／卸載 VLM（選用）

- **網頁操作**：瀏覽 `http://<orin-ip>:7860`，取消勾選 **「暫停推論」** 即開始推論；需要立即釋放 Orin 8GB 記憶體（例如執行 `orin_train.sh` 前）按 **「卸載模型」**（自動切換為暫停並通知 Ollama 卸載權重）。
- **Orin SSH 操作**：
  ```bash
  # [Orin]
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  ros2 param set /vlm_node paused false
  ```
  - **說明**：於執行中動態恢復 `/vlm_node` 推論排程（因 `orin_auto.sh` 鎖定 `LOCALHOST`，SSH 端必須帶入相同環境變數）。
  - **系統改變**：開始依設定間隔呼叫 Ollama 並將結果發佈至 `/qwen3vl/result`（同時寫入該趟 `$OUT/bag/`）。

---

## 獨立測試與檢查工具（非最終啟動）

以下腳本用於分項驗證，執行前請先確認 Orin 上**沒有**其他實車 ROS 程式在跑（避免串口與 `/dev/video0` 衝突），且符合開機供電順序。

### 1. 唯讀感測器全開（不動馬達）
```bash
# [Orin]
source /opt/ros/jazzy/setup.bash && source ~/racecar_ws/install/setup.bash
ros2 launch wro2026_bringup sensors.launch.py
```
- **前置條件**：STM32 與光達 USB 已接妥。
- **說明與系統改變**：啟動唯讀底盤回授、光達 `/scan`、URDF TF 與唯讀 Foxglove（`:8765`）；不發送馬達指令，不寫入磁碟。按 `Ctrl+C` 結束。

### 2. 自動化唯讀硬體檢查（不動馬達）
```bash
# [Orin]
bash ~/racecar_ws/tools/orin_check.sh
# 選用：加錄 20 秒 rosbag
bash ~/racecar_ws/tools/orin_check.sh --bag 20
```
- **前置條件**：STM32 與光達 USB 已接妥，無殘留 ROS 節點。
- **說明與系統改變**：檢查串口、節點、topic 頻率、電池、TF 與光達有效點數；輸出報告至 `~/r550_check/<時間>/`。

### 3. 單獨 C70 相機＋VLM 唯讀測試（不動馬達）
```bash
# [Orin 終端 1] 啟動 C70 相機並以 5 Hz 發佈壓縮影像
source /opt/ros/jazzy/setup.bash && source ~/racecar_ws/install/setup.bash
ros2 launch wro2026_camera_c70 wall.launch.py image_rate:=5.0

# [Orin 終端 2] 啟動 VLM 節點與 Gradio（:7860）
source /opt/ros/jazzy/setup.bash && source ~/racecar_ws/install/setup.bash
export PYTHONPATH="/opt/venv/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
ros2 launch qwen3vl_ros qwen3vl.launch.py use_mock_camera:=false
```
- **前置條件**：C70 相機已接上 `/dev/video0`；已完成 `orin_setup_vlm.sh` 且 `ollama` 服務運行中；終端 1 **必須**傳入 `image_rate:=5.0`（`c70_wall.yaml` 預設 `0.0` 不發佈影像）。
- **說明與系統改變**：`wall_node` 輸出 `/camera/image/compressed`，`vlm_node` 直接以 `paused:=false` 啟動推論並開啟 `http://<orin-ip>:7860` 與 `/qwen3vl/result`；不碰馬達，不寫入 rosbag。

### 4. 鍵盤架空遙控測試（會動馬達）
```bash
# [Orin]
bash ~/racecar_ws/tools/orin_teleop.sh
```
- **前置條件**：**四輪完全架空離地**、手放紅色 Motor 開關旁、依提示輸入 `YES`。
- **說明與系統改變**：以鍵盤發送 `/cmd_vel`（限速 `<= 0.15 m/s`、逾時 `0.3 s`）；於 `~/r550_teleop/<時間>/` 寫入 `drive.csv` 與 `base.log`。

### 5. 鍵盤駕駛建圖與錄製訓練資料（會動馬達）
```bash
# [Orin]
bash ~/racecar_ws/tools/orin_map.sh
```
- **前置條件**：場地淨空、拔除充電器、手可觸及 Motor 開關、依提示輸入 `YES`。
- **說明與系統改變**：啟動 `drive_map.launch.py`（含 Foxglove `:8765` 與 MCAP rosbag）並以鍵盤控制行駛（限速 `<= 0.15 m/s`）；結束時存地圖與錄影至 `~/r550_map/<時間>/`。

---

## 可連線 Port 一覽

| Port | 協定 | 服務／節點 | 用途與認證 | 啟動來源 |
|---|---|---|---|---|
| **8443** | HTTPS | `orin_launcher.py`（`r550-launcher`） | 手機啟動頁（電量、模式切換、開始／停止、訓練）。需 `?k=<launcher_token>`（Orin `~/.r550_web/launcher_token`） | Orin 開機 systemd |
| **8080** | HTTPS | `web_teleop_node` | 手機駕駛頁（手動按鍵、搖桿、按住「自動」行駛）。需 `?k=<drive_token>`（Orin `~/.r550_web/drive_token`） | `orin_auto.sh` |
| **7860** | HTTP | `vlm_node`（Gradio） | Qwen3-VL 即時影像與描述、119 語種切換、Prompt／間隔、暫停推論與卸載模型 | `orin_auto.sh`（軟性）或 `qwen3vl.launch.py` |
| **8765** | WebSocket (`ws://`) | `foxglove_bridge` | Foxglove Studio 即時監看 `/map`、`/scan`、TF（**純唯讀**，禁止客戶端發佈） | `sensors.launch.py` / `drive_map.launch.py` |
| **11434** | HTTP（本機 `127.0.0.1`） | `ollama` | VLM 推論後端 API（`/v1/chat/completions`、`/api/generate`、`/api/ps`） | Orin `ollama` systemd |

---

## 硬性限制與禁止事項

- **供電順序**：嚴禁車子電源 OFF 時讓 Orin 開機（USB 反向供電會觸發 STM32 低電壓警報）；關機須先 `sudo shutdown now` 等燈熄風扇停，再拔 Orin DC、關車電源。
- **電壓保護**：啟動頁 `< 11.0 V` 拒絕啟動（長測門檻 `11.3 V`；STM32 於 `10 V` 斷馬達，電池約 `9 V` 斷電，低於 `10.5 V` 請充電）。
- **速度與逾時上限**：`orin_auto.sh` 限速 `<= 0.12 m/s`（啟動頁固定 `0.10 m/s`）、限時 `10–600 s`、`/cmd_vel` 逾時 `0.3 s`、放開「自動」鍵 `0.35 s` 內停車；`orin_teleop.sh` / `orin_map.sh` 限速 `<= 0.15 m/s`。
- **硬體獨佔**：STM32 串口（`by-id/...0002-if00`）、N10P 光達串口（`by-id/...0001-if00`）與 C70 相機（`/dev/video0`）皆為單程序獨佔，不可重複啟動。
- **目錄與套件保護**：禁止覆蓋 Orin 舊備份 `~/ros2_ws`；`~/ros2_racecar_git` 不得與 `~/racecar_ws` 重疊；`src/wro2026_sim` 絕不部署至 Orin；`qwen3vl_ros` 為純唯讀旁路，不得接入 `/cmd_vel`。

> 本機 WSL2 Docker 模擬與 `mock_camera` 自動化測試請見 [src/qwen3vl_ros/README.md](src/qwen3vl_ros/README.md)。完整操作細節與排錯請見 [docs/real/RUNBOOK.md](docs/real/RUNBOOK.md)。
