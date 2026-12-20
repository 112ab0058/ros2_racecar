# R550 ROS 2 Autonomous Racecar

WHEELTEC R550 mini 阿克曼平台（Jetson Orin JetPack 7.2 + C30D STM32 + LSLIDAR N10P + C70 USB 相機）之純 Docker 重構專案，採用 ROS 2 Jazzy、平行**執行工作區**隔離與四層單向控制架構。

> **文件分工原則**：本檔與操作手冊專職「索引與快速入門」，具體行為以程式碼實作為唯一真相；硬體幾何、環境契約與物理世界缺陷帳本請查閱權威參考文件。

---

## 分層架構邊界

系統嚴格切分為 L4 → L3 → L2 → L1 四層單向控制與兩個平級旁路，套件間嚴禁直接 `import` 彼此內部程式，一律透過 `r550_msgs`、標準 ROS 2 介面與 `ament_index` Schema 協作。

```mermaid
flowchart TB
    subgraph Sidecars["平級旁路（不直接接管路徑規劃）"]
        WEB["操作控制台 :9443 & 唯讀監看台 :9444 (r550_web)<br/>控車授權 / 8-way D-pad / Schema 調參 / 資源與地圖唯讀觀測"]
        VLM["視覺語言旁路 (r550_vlm)<br/>唯讀觀察 / OpenAI -> 獨立推論容器"]
    end
    subgraph L4["L4 任務決策層"]
        MIS["任務狀態機 (r550_mission)<br/>繞場任務 / 彎道倒車調向 / 粉色口袋停車"]
    end
    subgraph L3["L3 導航規劃層"]
        NAV["阿克曼 Nav2 (r550_navigation)<br/>SmacPlannerHybrid (Reeds-Shepp) + RPP"]
    end
    subgraph L2["L2 感知與融合層"]
        SLAM["EKF + 邊跑邊建 slam_toolbox (r550_navigation)"]
        VIS["2D 色彩偵測 (r550_hsv) + 光達影像融合 (r550_fusion)"]
    end
    subgraph L1["L1 硬體驅動與安全閘層"]
        GATE["安全閘 & 底盤驅動 (r550_base)"]
        SENS["N10P 唯讀光達 (r550_lidar) & usb_cam (C70)"]
    end

    WEB -->|"授權心跳 / /cmd_vel_teleop / 模式服務"| MIS
    WEB -->|"安全授權 / /cmd_vel_teleop"| GATE
    WEB -.->|"Parameter Service (settings_schema)"| L4
    WEB -.->|"Parameter Service"| L3
    WEB -.->|"Parameter Service"| L2
    WEB -.->|"Parameter Service"| L1
    MIS -->|"Nav2 Action 滾動目標"| NAV
    SLAM -->|"/map, /odometry/filtered"| NAV
    SLAM -->|"/map, TF"| MIS
    VIS -->|"/perception/targets"| MIS
    NAV -->|"/cmd_vel_nav"| GATE
    SENS -->|"/scan"| SLAM
    SENS -->|"/scan (ScanStill)"| GATE
    SENS -->|"/camera/image/compressed (唯讀)"| VLM
    SENS -->|"/camera/image/compressed & /scan"| VIS
```

---

## 套件索引（實作為真相來源）

| 套件 | 層級 | 車載抽取 | 原始碼位置 | 核心職責 |
|---|---|---|---|---|
| `r550_msgs` | 共用契約 | 是 | [`src/r550_msgs`](src/r550_msgs) | 自訂訊息與服務（任務狀態、安全心跳、視覺目標、VLM 結果） |
| `r550_description` | L1 描述 | 是 | [`src/r550_description`](src/r550_description) | 後軸中心 `base_link` URDF 與靜態感測器 TF |
| `r550_base` | L1 硬體與安全 | 是 | [`src/r550_base`](src/r550_base) | C30D 串口編解碼、`ZUPT + ScanStill` 歸零、最高優先權**安全閘** |
| `r550_lidar` | L1 感測 | 是 | [`src/r550_lidar`](src/r550_lidar) | N10P 108-byte 唯讀驅動、偏差扣除、遮罩與車身內異物檢查 |
| `r550_hsv` | L2 色彩感知 | 是 | [`src/r550_hsv`](src/r550_hsv) | Pillow/NumPy 紅／綠／粉 2D 色彩偵測與方位角估測 |
| `r550_fusion` | L2 跨感測融合 | 是 | [`src/r550_fusion`](src/r550_fusion) | 光達點雲聚類與相機內外參投影融合至 `map` 三維目標 |
| `r550_navigation` | L2–L3 感知導航 | 是 | [`src/r550_navigation`](src/r550_navigation) | `EKF`、常駐**邊跑邊建** `slam_toolbox`、阿克曼 Nav2 |
| `r550_mission` | L4 任務決策 | 是 | [`src/r550_mission`](src/r550_mission) | **任務狀態機**、滾動目標**繞場任務**、**彎道倒車調向**、粉色停車 |
| `r550_web` | 旁路操作／監看 | 是 | [`src/r550_web`](src/r550_web) | `:9443` **操作控制台**與 `:9444` **唯讀監看台**（雙埠隔離、堆疊管理） |
| `r550_vlm` | 旁路語意觀察 | 是 | [`src/r550_vlm`](src/r550_vlm) | 唯讀**視覺語言旁路**（OpenAI 相容介面連線獨立推論容器） |
| `r550_bringup` | 啟動整合 | 是 | [`src/r550_bringup`](src/r550_bringup) | 實車（`real_stack`）與模擬（`sim_stack`）啟動整合及 C70 組態 |
| `r550_sim` | 模擬環境 | **否** | [`src/r550_sim`](src/r550_sim) | Gazebo Harmonic 1:1 阿克曼車模與賽道（僅供 `sim` 容器測試） |

---

## 環境需求與快速開始

- **環境需求**：NVIDIA JetPack 7.2（L4T `r39.2` / Ubuntu 24.04 / CUDA `13.2.1`）、Docker Engine、`nvidia-container-toolkit`。宿主倉庫、`../ws` 與 `../var` 可放置於任意使用者目錄（例如 `~/ros2_racecar`），容器內固定掛載至 `/srv/projects/{repo,ws,var}`。

> 首次 JetPack 7.2 宿主機準備（含 CDI hook 設定）、`.env` 說明與輪胎離地架空首測流程，請見 [`docs/RUNBOOK.md`](docs/RUNBOOK.md)。

### 1. 實車 Orin 部署（Docker `orin` profile）

```bash
# 複製環境變數範本並依實際路徑確認 .env
cp .env.example .env

# 建置並常駐啟動 r550-orin（自動啟動 :9443 操作控制台與 :9444 唯讀監看台）與 ollama 容器
docker compose --profile orin up -d --build

# 進入容器抽取並編譯車載執行工作區至 ../ws（自動排除 r550_sim）
docker exec -it r550-orin bash -lc "bash /srv/projects/repo/tools/sync_and_build.sh"

# 取得操作控制台權杖
cat ../var/certs/console_token
```

啟動後以瀏覽器開啟：
- **操作控制台**：`http://<Orin_IP>:9443/?k=<token>`（設 `R550_WEB_TLS=true` 可啟用選配 HTTPS）
- **唯讀監看台**：`http://<Orin_IP>:9444`（免登入檢視即時遙測、相機畫面、`stack.log`、資源與地圖）

### 2. 本地模擬測試（Docker `sim` profile，Gazebo Harmonic + Ollama）

```bash
# 建置並啟動背景 Ollama 推論容器
docker compose --profile sim build
docker compose --profile sim up -d ollama

# 進入一次性模擬容器編譯車載套件與 r550_sim，啟動無頭模擬總成
docker compose --profile sim run --rm r550-sim
```

---

## 開發目標與解耦待辦索引

- **當前主體與唯一核心 Goal**：純 Docker（JetPack 7.2）基座、雙埠讀寫分離網頁（`:9443` 極簡 8-way D-pad 控車＋`:9444` 唯讀資源與遙測監看）、實車黑泡棉防漂移 SLAM 保護、以及「L2 融合＋L3/L4 已知自由區**彎道倒車調向**＋跨圈粉色口袋入庫即完工」自主繞場閉環。
- **解耦待辦事項（主體穩定後依序推進）**：見 [`docs/BACKLOG.md`](docs/BACKLOG.md)（`WallHeading` 陀螺儀比例直道自校正、VLM 單次觸發與線上健康燈號、以 `llama-server` 替換 `ollama`）。

---

## 文件導覽（兩類分工）

| 類別 | 文件 | 用途 |
|---|---|---|
| **索引與快速入門** | [`README.md`](README.md) | 系統邊界、套件原始碼索引與純 Docker 快速啟動 |
| **索引與快速入門** | [`docs/RUNBOOK.md`](docs/RUNBOOK.md) | JetPack 7.2 宿主準備、容器操作、架空首測與故障排除 |
| **權威參考與契約** | [`docs/REFERENCE.md`](docs/REFERENCE.md) | 硬體幾何、協定、JetPack 7.2 基準與 `.env`／常數益處索引 |
| **權威參考與契約** | [`docs/PHYSICAL_DEFECTS.md`](docs/PHYSICAL_DEFECTS.md) | 實車物理世界缺陷、時間點、根因與具名常數編年帳本 |
| **權威參考與契約** | [`docs/BACKLOG.md`](docs/BACKLOG.md) | 解耦待辦事項追蹤清單 |
| **權威參考與契約** | [`GLOSSARY.md`](GLOSSARY.md) | 領域權威詞彙表 |
| **權威參考與契約** | [`docs/adr/`](docs/adr/0001-sibling-runtime-workspace-and-var-under-srv.md) | 架構決策紀錄（ADR-0001 至 ADR-0005） |
| **權威參考與契約** | [`AGENTS.md`](AGENTS.md) / [`docs/agents/coding-guide.md`](docs/agents/coding-guide.md) | 代理安全守則、開發規範與 `# Ref:` 註解追蹤契約 |
