# R550 ROS 2 Autonomous Racecar

WHEELTEC R550 mini 阿克曼平台（Jetson Orin + C30D STM32 + LSLIDAR N10P + C70 USB 相機）之潔淨重構專案，採用 ROS 2 Jazzy、平行**執行工作區**隔離與四層單向控制架構。

## 目錄與執行架構

- **原始碼倉庫 (Source Repository)**：`/srv/projects/wro_r550-ros2-racecar`（完整原始碼、模擬套件、容器定義、測試與文件）
- **執行工作區 (Runtime Workspace)**：`/srv/projects/ws`（由 [`tools/sync_and_build.sh`](tools/sync_and_build.sh) 依 [`tools/runtime_packages.txt`](tools/runtime_packages.txt) 抽取車載套件編譯，明確排除 `r550_sim`）
- **執行期狀態目錄 (`var`)**：`/srv/projects/var`（`certs/`、`config/`、`maps/`、`bags/`、`logs/`，不污染版本控制）

## 套件職責總覽

| 套件 | 所屬層級 | 車載抽取 | 核心職責 |
|---|---|---|---|
| `r550_msgs` | 共用契約 | 是 | 跨層自訂訊息與服務（任務狀態、安全授權心跳、視覺目標、VLM 推論結果） |
| `r550_description` | L1 描述 | 是 | 以後軸中心 `base_link` 為原點之 URDF 與靜態 TF |
| `r550_base` | L1 硬體與安全 | 是 | C30D 串口編解碼、`ZUPT + ScanStill` 偏置估計、最高優先權**安全閘** |
| `r550_lidar` | L1 感測 | 是 | N10P 108-byte 唯讀驅動、480 束 `/scan`、測距偏差扣除與車身扇區遮罩 |
| `r550_navigation` | L2–L3 感知導航 | 是 | `EKF`、常駐**邊跑邊建** `slam_toolbox`、阿克曼 `Nav2`（`SmacPlannerHybrid` + RPP） |
| `r550_mission` | L4 任務決策 | 是 | **任務狀態機**、滾動前視目標點**繞場任務**、**視覺事件狀態**插槽 |
| `r550_web` | 旁路操作介面 | 是 | `:9443` **統一控制台**（FastAPI TLS、死人開關、Schema 自動發現、堆疊管理） |
| `r550_vlm` | 旁路語意觀察 | 是 | 唯讀**視覺語言旁路**（OpenAI 相容 Ollama 推論與模型卸載） |
| `r550_bringup` | 啟動整合 | 是 | 實車（`real_stack.launch.py`）與模擬（`sim_stack.launch.py`）啟動整合與官方 `usb_cam`／C70 標定組態 |
| `r550_sim` | 模擬環境 | **否** | Gazebo Harmonic 1:1 阿克曼車模與環狀賽道（僅供本地 / `sim` 容器測試） |
| `r550_hsv` / `r550_fusion` | 第二階段擴充 | 預留 | 可插拔 2D 顏色遮罩與光達／影像投影融合節點 |

## 快速啟動

> 原生 Jetson Orin 安裝、`systemd` 常駐服務（`:9443` **統一控制台**）與輪胎離地架空首測流程，請見 [`docs/RUNBOOK.md`](docs/RUNBOOK.md)。

### 1. Docker 部署（實車 Orin 容器備援）

```bash
# 1. 於 Orin 主機端更新原始碼倉庫（因容器內 repo 為唯讀掛載 :ro，無法在容器內執行 --pull）
git -C /srv/projects/wro_r550-ros2-racecar pull --ff-only

# 2. 在背景常駐啟動 r550-orin 容器（runtime 映像，掛載 /dev、host 網路與平行 ws/var）
docker compose --profile orin up -d r550-orin

# 3. 進入常駐容器 shell（entrypoint 會自動載入 ROS 2 Jazzy、/opt/venv 與既有 ws）
docker exec -it r550-orin bash

# 4. 於容器內抽取並編譯車載執行工作區至 /srv/projects/ws（自動排除 r550_sim）
bash /srv/projects/wro_r550-ros2-racecar/tools/sync_and_build.sh
source /srv/projects/ws/install/setup.bash

# 5. 檢查 logind Linger、Wi-Fi 省電模式與 C30D/N10P/C70 硬體裝置是否被其他程序佔用
python3 /srv/projects/wro_r550-ros2-racecar/tools/preflight.py --json

# 6a. 建議方式：啟動 :9443 統一控制台（HTTPS/WSS），於網頁進行遙控授權與一鍵啟停 ROS 堆疊
ros2 run r550_web web_console

# 6b. 或直接由 CLI 啟動實車總成（預設 enable_commands:=false 鎖住馬達、launch_web:=false）
ros2 launch r550_bringup real_stack.launch.py
```

* 若需啟用 VLM 旁路推論，可在容器內或主機端另啟常駐 `ollama serve`（`runtime` 映像已內建 Ollama）。
* 結束時若要關閉背景常駐的 `r550-orin` 容器，於主機執行 `docker compose --profile orin down`。

### 2. Docker 跑模擬（本地 Gazebo Harmonic + Ollama）

```bash
# 1. 建置本地模擬映像（首次或 Dockerfile 變更時執行）
docker compose --profile sim build

# 2. 在背景常駐啟動 Ollama 容器（供 r550_vlm 唯讀視覺語言旁路連線；設為 unless-stopped 常駐）
docker compose --profile sim up -d ollama

# 3. 啟動並進入一次性模擬容器（含 Gazebo Harmonic，工作目錄為 /srv/projects，退出後自動刪除該容器）
docker compose --profile sim run --rm r550-sim

# 4. 於容器內抽取並編譯車載執行工作區（寫入命名卷 /srv/projects/ws，會自動排除 r550_sim）
bash /srv/projects/wro_r550-ros2-racecar/tools/sync_and_build.sh --pull
source /srv/projects/ws/install/setup.bash

# 5. 額外將模擬專用套件 r550_sim 編譯至暫存 overlay（不污染原始碼倉庫與車載 ws）
mkdir -p /tmp/sim_ws && colcon --log-base /tmp/sim_ws/log build --base-paths /srv/projects/wro_r550-ros2-racecar/src/r550_sim --build-base /tmp/sim_ws/build --install-base /tmp/sim_ws/install
source /tmp/sim_ws/install/setup.bash

# 6. 啟動模擬總成（預設無頭模式；若要同時開啟 :9443 統一控制台請加上 launch_web:=true）
ros2 launch r550_bringup sim_stack.launch.py headless:=true launch_web:=true
```

* 需要觀看 Gazebo 3D 畫面時，將 `headless:=true` 改為 `headless:=false`（Compose 已掛載 X11 / WSLg 顯示介面）。
* 結束模擬時先於執行 `ros2 launch` 的終端機按 `Ctrl+C`（或在 `:9443` 點「關閉全部節點」），再 `exit` 離開 `r550-sim` 容器；最後若要關閉背景常駐的 `r550-ollama` 容器，於主機執行 `docker compose --profile sim down`。

## 活文件導覽（受眾三分法）

| 類別 | 文件 | 用途 |
|---|---|---|
| **概念與圖解** | [`README.md`](README.md) | 專案入口、套件總覽與快速啟動 |
| **概念與圖解** | [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | L1–L4 分層架構、旁路邊界與通訊契約圖解 |
| **概念與圖解** | [`docs/OPERATIONS_FLOW.md`](docs/OPERATIONS_FLOW.md) | 開機待命、預檢、**繞場任務**與**安全閘**運作流程圖 |
| **規範與決策契約** | [`AGENTS.md`](AGENTS.md) | AI 代理協作規則、實車安全守則與零耦合禁令 |
| **規範與決策契約** | [`GLOSSARY.md`](GLOSSARY.md) | 領域權威詞彙表 |
| **規範與決策契約** | [`docs/adr/`](docs/adr/0001-sibling-runtime-workspace-and-var-under-srv.md) | 架構決策紀錄（ADR-0001 至 ADR-0004） |
| **查詢與操作速查** | [`docs/HARDWARE.md`](docs/HARDWARE.md) | 車體幾何、不對稱轉彎半徑、串口封包與校正參數表 |
| **查詢與操作速查** | [`docs/RUNBOOK.md`](docs/RUNBOOK.md) | 原生安裝、平行部署、`systemd` 服務、架空檢查與 Docker 備援指令 |
