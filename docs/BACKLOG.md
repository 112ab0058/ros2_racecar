# R550 解耦待辦事項 (Backlog)

本文件收錄**與當前核心目標完全解耦**的增強與最佳化項目。所有項目皆應等待主體基座（純 Docker JetPack 7.2、雙 Port 控制台與監看台、**安全閘**清晰化）及唯一核心 Goal（L2 融合＋L3/L4 **彎道倒車調向**＋跨圈粉色口袋停車）穩定驗收後，再依序獨立推進。

---

## B1. 漂移修正 B — 移植 `WallHeading` 陀螺儀比例因子直道自校正節點

- **動機與物理根據**：見 [PHYSICAL_DEFECTS.md#PHY-09](PHYSICAL_DEFECTS.md#PHY-09)。ICM20948 陀螺儀比例因子會隨晶片溫度跨日浮動 `0.1%–0.7%`，寫死 `gyro_scale = 1.0032` 隔天可能過補或欠補，造成每圈 `0.5°–1.5°` 微幅累積誤差。
- **解耦邊界**：作為獨立節點（或納入 `r550_lidar`／獨立套件）訂閱 `/scan` 與 `/odom`，在每段直道對比光達牆線方向變化與陀螺儀積分，發布絕對／校正後航向給 `EKF` 融合，不修改現有 `ZUPT + ScanStill` 零點歸零與任務狀態機邏輯。
- **驗收訊號**：於多圈實車紀錄重播與現場地面驗證中，平均過起點航向誤差壓低至 `< 1.0°` 且不假設賽道四角垂直。

---

## B2. 視覺語言旁路進階互動與線上健康診斷

- **動機與邊界**：目前主體已將**視覺語言旁路**（`r550_vlm`）修復為預設 `qwen3.5:0.8b`、`180 s` 逾時、`reasoning_effort='none'` 及失敗顯式回報。進階互動功能不影響自動繞場，留待主體穩定後獨立補齊。
- **預計範圍**：
  1. 新增 `std_srvs/Trigger` 服務 `/vlm/trigger_once` 與前端「單次立即分析」按鈕（維持 `paused=true` 下按需抽檢一幀）；
  2. 新增診斷端點優先探測 OpenAI 標準 `GET /v1/models`（維持後端無關，相容 Ollama 與未來 `llama-server`），於界面顯示「節點在線／相機串流／推論後端／目標模型就緒」四項燈號；
  3. 提供堆疊背景日誌（`var/logs/stack.log`）尾部檢視端點與遮罩過濾。

---

## B3. 以 `llama.cpp` 的 `llama-server` 替換 `ollama` 推論容器

- **動機與邊界**：目前 `r550_vlm` 推論已透過標準 OpenAI `/v1/chat/completions` 與獨立 `ollama` 容器解耦，並已先套用 `LLAMA_ARG_CACHE_RAM=0` 防護 8 GB RAM 膨脹（[PHYSICAL_DEFECTS.md#PHY-14](PHYSICAL_DEFECTS.md#PHY-14)）。
- **預計範圍**：
  1. 在 Docker 編排以編譯針對 Jetson Orin `sm_87` CUDA `13.2` 的 `llama-server`（附 `--mmproj` 與 `--cache-ram 0`）容器取代 `ollama` 服務，消除 Ollama wrapper 額外記憶體常駐與冷載入開銷；
  2. 清理 `r550_vlm` 中僅剩的 Ollama 專屬 `/api/generate` (`keep_alive: 0`) 卸載依賴，改為後端無關的模型切換／容器記憶體管理介面。
