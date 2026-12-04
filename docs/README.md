# 文件索引

先讀 [STATUS.md](STATUS.md)。接手（換人或換新對話）先讀 **[HANDOFF_2026-11-30.md](HANDOFF_2026-11-30.md)**：環境、路徑、車上的版本、郵件、還沒做完的事。

## 研究（`research/`）：專題報告的素材

| 文件 | 用途 |
|---|---|
| [research/PROJECT_PLAN.md](research/PROJECT_PLAN.md) | **專題規劃：模組與演算法總表、做事順序、要調的參數、實驗、風險、要買的東西** |
| [research/DETAILED_PLAN.md](research/DETAILED_PLAN.md) | **步驟 7 以後的詳細執行規劃：每一步的小步驟、誰做（Ray / Claude Code / chat）、完成標準、砍的順序** |
| [research/LOGBOOK.md](research/LOGBOOK.md) | 研究日誌：每次工作的目的、做法、數據、問題、學到的東西 |
| [research/REPORT_DATA.md](research/REPORT_DATA.md) | **12 月報告的實驗數據**：E1–E4 的表、從哪幾趟算的、怎麼重算、圖和影片在哪（12-01） |
| [research/R550_STUDY_NOTES.md](research/R550_STUDY_NOTES.md) | 廠商資料研讀筆記：C30D、開機流程、阿克曼運動學、馬達 PI、電源、**串口協定**、Orin 怎麼接車子 |
| [research/LEARNING_PATH.md](research/LEARNING_PATH.md) | 各階段要懂的觀念和小練習（時程以 PROJECT_PLAN 為準） |

## 實車（`real/`）

| 文件 | 用途 |
|---|---|
| [real/FIELD_REVIEW.md](real/FIELD_REVIEW.md) | **場地測試總整理與問題清單**（11-11～11-28）：量過的數字、每次場地重點、全部未解問題、不要重做的實驗 |
| [real/R550_HARDWARE.md](real/R550_HARDWARE.md) | R550 mini akm 實物盤點：C30D、N10P 光達、C70 相機、尺寸、電源 |
| [real/RUNBOOK.md](real/RUNBOOK.md) | 操作手冊：部署、build、開機順序、只聽 STM32、啟動 node、充電、疑難排解 |
| [real/NETWORK.md](real/NETWORK.md) | 網路：IP / MAC、路由器綁定、NetBird、Foxglove、WSL 看不到 Orin 的原因、`ROS_DOMAIN_ID` |
| [real/ORIN_BACKUP.md](real/ORIN_BACKUP.md) | Orin 狀態備份與 SD 卡映像的做法、還原步驟 |
| [../src/wro2026_base_r550/README.md](../src/wro2026_base_r550/README.md) | R550 底盤 package：協定、只讀 node、`listen` 工具 |
| [../src/wro2026_lidar_n10p/README.md](../src/wro2026_lidar_n10p/README.md) | N10P 光達 driver（純 Python、只讀）：協定、`/scan` node、`listen` 工具 |
| [../src/wro2026_description/README.md](../src/wro2026_description/README.md) | URDF / TF：光達、IMU 裝在車上的位置 |
| [../src/wro2026_camera_c70/README.md](../src/wro2026_camera_c70/README.md) | C70 相機：校正檔、找黑牆牆腳的 `wall_node`（補光達的盲區） |
| [../src/wro2026_imitation/README.md](../src/wro2026_imitation/README.md) | 模仿學習（取資料、訓練、`bc_node`）、轉彎規則、預測式打滿、2-D 場地模擬 |
| [../src/wro2026_sim_r550/README.md](../src/wro2026_sim_r550/README.md) | R550 的 Gazebo 模擬（暫時裝在 Orin） |
| [real/tasks/](real/tasks/) | 任務計畫和報告（10-20 長時間測試、10-27 模擬循跡實驗、11-26 晚上場地、11-28／11-30 的場地清單；**下次場地：12-05 那份**） |

## 模擬（`sim/`，已結束，只當參考）

| 文件 | 用途 |
|---|---|
| [sim/FIELD_PLAN_160CM.md](sim/FIELD_PLAN_160CM.md) | 160 × 160 cm 場地的尺寸與材料（**實體場地也用這份**） |
| [sim/SPEC.md](sim/SPEC.md) | 模擬線的 Phase 規格；實車不套用 |
| [sim/GAZEBO_PERFORMANCE.md](sim/GAZEBO_PERFORMANCE.md) | WSL 上 Gazebo 的效能設定 |
| [sim/ROS2_WSL_NETWORK.md](sim/ROS2_WSL_NETWORK.md) | WSL 的 ROS 2 網路設定 |
| [sim/WORKSPACE_MAP.md](sim/WORKSPACE_MAP.md) | WSL 工作區與 repo 的對照 |

## 封存（`archive/`，內文不再更新）

| 文件 | 用途 |
|---|---|
| [archive/sim_phases/](archive/sim_phases/CURRENT_STATE.md) | 模擬 Phase 2–7 的狀態與證據摘要 |
| [archive/handoff_2026-10-09/](archive/handoff_2026-10-09/README.md) | 2026-10-09 從模擬轉實車的交接包 |
