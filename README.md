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

```bash
# 1. 本地 sim 容器（含 Gazebo Harmonic + Ollama）
docker compose --profile sim up -d ollama
docker compose --profile sim run --rm r550-sim

# 2. 車載執行工作區抽取與建置
bash tools/sync_and_build.sh --pull

# 3. 系統與硬體佔用預檢
python3 tools/preflight.py --json

# 4. 啟動實車 / 模擬總成（或由 :9443 統一控制台啟動）
ros2 launch r550_bringup real_stack.launch.py
ros2 launch r550_bringup sim_stack.launch.py headless:=true
```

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
