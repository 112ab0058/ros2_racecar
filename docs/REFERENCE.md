# R550 硬體規格與環境契約參考基準

本文件為全系統**物理幾何、硬體協定、JetPack 7.2 系統基準與 Docker／環境變數設定**的唯一權威參考來源。凡程式碼、YAML 或容器編排引用本文件之常數或預設值，須依 [coding-guide.md](agents/coding-guide.md) 標註 `# Ref: docs/REFERENCE.md#<錨點ID>`；若實作與本文件不符，以本文件為準修正實作（物理缺陷成因與歷史數據另見 [PHYSICAL_DEFECTS.md](PHYSICAL_DEFECTS.md)）。

---

## 1. 硬體規格與幾何外參

### `#HW-GEOM` 車體幾何與感測器外參

座標系依 REP-103：`base_link` 為後軸中心離地 `0.035 m`（`+x` 向前、`+y` 向左、`+z` 向上）。

| 參數 / 常數意義 | 實測值 | URDF / SDF / 韌體基準值 | 備註 |
|---|---|---|---|
| 軸距 (`wheelbase`) | `~0.15 m` | `0.144 m` | 前輪轉向軸 `x = +0.144 m` |
| 後輪距 (`track width`) | `0.170 m` | `0.162 m` | 左右輪中心 `y = ±0.081 m` |
| 輪胎外徑 / 半徑 | `~0.068 m`（周長 `0.215 m`） | URDF `r = 0.035 m`；SDF `r = 0.0342 m` | 里程計有效周長 `0.208 m`（`vx_scale = 1.035`） |
| 輪寬 (`wheel width`) | `0.028 m` | `0.028 m` | — |
| 車身外框 (`footprint`) | `x ∈ [-0.031, +0.240] m`，`y ∈ [-0.095, +0.095] m` | Nav2 半寬 `0.095 m` + `padding 0.01 m` | 總長 `0.271 m`；含輪寬 `0.190 m`；外接圓半徑 `0.258 m` |
| 幾何中心軸向偏移 (`REAR_AXLE_TO_CHASSIS_CENTER_M`) | `+0.1045 m` | `x = +0.1045 m` | `(-0.031 + 0.240) / 2`，停車定位必須補償 |
| `base_link -> base_footprint` | `xyz = (0, 0, -0.035) m` | `rpy = (0, 0, 0)` | 後軸離地高度 `0.035 m` |
| `base_link -> laser_link` | `xyz = (0.13, 0, 0.115) m` | `rpy = (0, 0, 0)` | N10P 掃描面離地 `0.15 m` |
| `base_link -> imu_link` | `xyz = (0, 0, 0) m` | `rpy = (0, 0, 0)` | C30D 板載 ICM20948 |
| `base_link -> camera` (C70) | `x = 0.20 m`，離地 `0.1029 m` | `roll=-0.55°`, `pitch_down=-0.51°`, `yaw=+1.43°` | 地板視野 `±45°`，最近可視地板 `0.26 m` |

### `#HW-TRACK` 實體賽道物理基準

| 項目 | 基準規格 | 備註 |
|---|---|---|
| 封閉環狀走道寬度 | 目標 `0.45–0.60 m`，向下相容 `0.38 m` | 學校黑泡棉場地實測最窄 `0.38–0.39 m`；滾動目標邊距須自適應退讓至 `0.13 m` |
| 障礙物與粉色隔板高度 | 全部 `>= 0.15 m`（模擬世界設定 `0.20 m`） | 須高於 `0.15 m` N10P 光達掃描平面，確保光達與相機可同時觀測 |
| 粉色停車口袋佈局 | 「粉色隔板＋牆面」或「雙粉色隔板之間」 | 須容納車長 `0.271 m` × 車寬 `0.190 m`；雙側皆合法時選擇淨長較小側，入庫即原地完工 |

### `#HW-STEER` 阿克曼不對稱轉向、動力與安全閘極限

前輪轉向連桿左輪相對右輪約 `1.21x` 連桿比，導致左右滿舵實際地面轉彎半徑不對稱。

| 項目 | 數值 | 說明 |
|---|---|---|
| 原廠韌體左／右滿舵半徑 | 指令 `0.35 m` → 左 `0.403 m` / 右 `0.292 m` | 舊版 `MINI_AKM_MIN_TURN_RADIUS` |
| `1201b` 放寬左轉韌體 | 左指令 `0.315 m`（實測 `0.362 m`）；右指令 `0.35 m`（實測 `0.292 m`） | 左滿舵曲率 `+2.76 1/m`；右滿舵 `-3.43 1/m`；Nav2 `minimum_turning_radius = 0.36 m` |
| 舵機動態響應 | 實車延遲 `0.27 s`（含管線）、速率 `13.0 (1/m)/s` | Gazebo 設 `steer_p_gain = 20.0` (`τ ≈ 0.05 s`) |
| 直行曲率偏移 (`straight_trim`) | 初始約 `-0.0925 1/m` | 補償約 `1°` 左偏（`+0.13 1/m`） |
| **安全閘**預設速限 | 前進 `max_vx = 0.30 m/s`；倒車 `max_reverse_vx = 0.15 m/s`；`max_wz = 1.0 rad/s` | `max_accel = 0.5 m/s²`；CLI `enable_commands` 預設 `false` |
| **安全閘**保護門檻 | 指令逾時 `0.3 s`；回授逾時 `0.5 s`；不原地旋轉 `min_steer_vx = 0.02 m/s` | 手動按住逾時 `0.35 s`；自動斷線逾時 `0.5 s` |
| 電池與低電壓保護（E351S 3S2P） | STM32 斷電 `< 10.0 V`；**安全閘** `< 10.5 V`（LPF `2.0 s`，遲滯 `0.2 V` 至 `>= 10.7 V`）；任務拒絕起跑 `< 11.0 V` | Orin 由電池直接分流（不經底盤馬達電源開關） |

### `#HW-USB` USB 固定識別路徑與通訊埠警告

C30D 與 N10P 採用相同 CH9102 USB-UART 晶片（`1a86:55d4`），**僅能以序號 `0001` 與 `0002` 區分**，嚴禁寫死 `/dev/ttyACM0`：

| 裝置 | 固定路徑 | 通訊參數 | 接線與上電注意事項 |
|---|---|---|---|
| C30D STM32F407VET6 | `/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00` | `115200`, 8N1 | 接 C30D **中間** USB-C（右側為 Serial 1 燒錄口，嚴禁誤插）；上電後 **10 秒**內為單點陀螺儀歸零視窗，期間不可晃動車體 |
| LSLIDAR N10P | `/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00` | `460800`, 8N1 | 唯讀接收（啟動時不向光達傳送任何位元組） |
| C70 USB 相機 | `/dev/video0` | `1280x720` MJPG (`~30 fps`) | 由官方 `ros-jazzy-usb-cam` 驅動並發布 `/camera/image/compressed` |

### `#HW-C30D` C30D 串口封包格式（Big-Endian，20 Hz）

- **主機 → STM32 控制封包（11 Bytes）**：
  - `[0] 0x7B` Header | `[1] 0x00` Reserved（**必須為 `0x00`**，非零將觸發韌體自動回充模式） | `[2] 0x00` | `[3:5] int16` `vx*1000` mm/s | `[5:7] int16` `vy=0` | `[7:9] int16` `wz*1000` mrad/s | `[9]` `XOR(bytes[0..8])` | `[10] 0x7D` Tail
- **STM32 → 主機回授封包（24 Bytes）**：
  - `[0] 0x7B` | `[1]` `flag_stop` (`0`=正常) | `[2:4]` `vx/1000` (`vx_scale = 1.035`) | `[4:6]` `vy/1000` (`0`) | `[6:8]` `wz/1000` (`wz_scale = 1.01`, EKF 不用) | `[8:14]` `accel/1672.0` | `[14:20]` `gyro/3753.0` (`gyro_scale = 1.0032`) | `[20:22] uint16` `battery/1000.0` V | `[22]` `XOR(bytes[0..21])` | `[23] 0x7D`

### `#HW-N10P` N10P 光達封包與校正參數

| 參數 / 欄位 | 數值 / 格式 | 說明 |
|---|---|---|
| 封包結構（108 Bytes） | Header `0xA5 0x5A`，Len `0x6C`，Points `16`，`start_angle` (`5:7`/100°)，`16 x 6` 雙回波點，`end_angle` (`105:107`/100°)，Checksum (`sum[0:107] & 0xFF`) | 固定以槽位 `0..15` 線性內插角度；`0` 與 `0xFFFF` 視同無回波（`+inf`） |
| `/scan` 分箱與方向 | `bins = 480`（`0.75°/bin`），順時針轉逆時針 `(360 - lidar_deg) % 360` | 同一格取最近距離與對應強度 |
| `range_offset_m` | `0.036 m` | 於 `range_min (0.1)` / `range_max (25.0)` 檢查前扣除 |
| `mask_sectors_deg` | `'168:181,184:222'`（ROS 逆時針角度） | 遮罩車後 C30D 支架與 Orin USB 線材 |

### `#HW-C70` C70 相機內參（1280×720 MJPG）

| 項目 | 數值 |
|---|---|
| `camera_matrix` | `[822.81496, 0, 584.22601, 0, 819.18716, 400.34584, 0, 0, 1]` |
| `distortion_model` | `plumb_bob` |
| `distortion_coefficients` | `[-0.42435401, 0.19541575, -0.00017136702, 0.0044616257, -0.048002669]` |
| `projection_matrix` | `[695.42261, 0, 690.94928, 0, 0, 818.04938, 399.7898, 0, 0, 0, 1, 0]` |

---

## 2. 系統環境與純 Docker 設定索引

### `#ENV-JETPACK` Jetson Orin 實機環境基準

| 元件 | 基準版本 | 說明 |
|---|---|---|
| 平台與軟體堆疊 | **NVIDIA JetPack 7.2**（Jetson Linux L4T `r39.2`） | Arm SBSA 對齊架構，須與宿主刷機版本一致 |
| 作業系統 / 核心 | **Ubuntu 24.04 LTS** (`aarch64`) / Linux Kernel `6.8` | 與 ROS 2 Jazzy 原生對應 |
| CUDA / cuDNN / TensorRT | **CUDA `13.2.1`** / cuDNN `9.20.0` / TensorRT `10.16.2` | 對應 `CUDA_IMAGE=nvidia/cuda:13.2.1-cudnn-runtime-ubuntu24.04` |
| 容器 GPU 執行期 | `nvidia-container-toolkit` (`runtime: nvidia`) | Orin 原生 Docker Engine 須啟用 `nvidia` runtime 掛入 Tegra GPU 驅動 |

### `#ENV-DOCKER` 純 Docker 雙階段與雙容器拓樸

- **單一基底、雙階段映像**：`runtime` 階段包含 ROS 2 Jazzy、`/opt/venv`（`--system-site-packages` + `numpy<2`）、`ros-jazzy-foxglove-bridge` 與 Ollama；`sim` 階段繼承 `runtime` 疊加 Gazebo Harmonic。
- **執行期雙容器隔離**：`r550-orin`（或 `r550-sim`）與 `ollama` 分開為兩個容器服務，理由為：① **OOM 隔離**（VLM 記憶體暴衝不致連坐殺死 L1 **安全閘**）、② **重啟獨立**（重建 ROS 2 工作區免重載模型 133 秒）、③ **硬體權限隔離**（`ollama` 不碰 `/dev` 串口）、④ **後端可替換性**（未來抽換 `llama-server` 零影響 ROS 2 容器）。

### `#ENV-CONFIG` 環境變數與刻意固定常數索引

所有外部部署差異透過倉庫根目錄 `.env` 注入（範本見 `.env.example`）；標記為「固定」者皆具明確工程／安全益處，不可隨意改寫。

| 鍵名 / 常數 | 預設值 | 屬性 | 為何這樣設（設計益處） | 修改方式 |
|---|---|---|---|---|
| `CUDA_IMAGE` | `nvidia/cuda:13.2.1-cudnn-runtime-ubuntu24.04` | 可調 | 對齊 JetPack 7.2 (`r39.2`) 與桌面 CUDA 13.2，避免在 `Dockerfile` 寫死小版本 | `.env` 覆寫 build arg |
| `R550_ORIN_RUNTIME` | `nvidia` | 可調 | Jetson 原生 Docker 掛入 Tegra GPU；無 GPU toolkit 除錯可改 `runc` | `.env` |
| `R550_DOCKER_RUNTIME` | `runc`（`sim`）/ `nvidia`（`orin`） | 可調 | 桌面 Docker Desktop 依賴 `deploy.devices` 需 `runc`，Jetson 需 `nvidia` | `.env` |
| `R550_REPO_DIR` / `R550_WS_DIR` / `R550_VAR_DIR` | `.` / `../ws` / `../var`（宿主支援任意使用者目錄如 `~/ros2_racecar`，容器內固定掛至 `/srv/projects/{repo,ws,var}`） | 可調掛載來源 / 容器內固定 | 宿主端可自由置於任意使用者目錄；容器內部路徑固定讓 `entrypoint` 與腳本 100% 可重現 | `.env`（宿主路徑） |
| `R550_OLLAMA_DIR` | `../var/ollama`（掛至 `/models/ollama`） | 可調來源 / 容器內固定 | 模型權重數 GB 持久化於宿主，重建容器不重下載 | `.env` |
| `ROS_DOMAIN_ID` | `10` | 可調 | 隔離預設 `0` 避免同網域其他開發機或賽場裝置串擾 | `.env` |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `LOCALHOST` | **實車預設固定** | 阻斷賽場 Wi-Fi 多播探索風暴與異機節點誤連 | `.env` |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | **固定** | FastDDS 共享記憶體搭配 `Linger=yes`，與 Nav2 / `slam_toolbox` 最穩定相容 | `.env` |
| `R550_WEB_PORT` | `9443` | 可調 | **操作控制台**專用埠（預設 HTTP/WS，與唯讀監看台隔離） | `.env` / CLI |
| `R550_MONITOR_PORT` | `9444` | 可調 | **唯讀監看台**獨立埠（預設 HTTP/WS、免登入，含相機與 `stack.log`，零控制心跳） | `.env` / CLI |
| `R550_WEB_TLS` | `false` | 可調 | 預設使用區域網路 HTTP/WS 免自簽憑證步驟；設為 `true` 可啟用選配 HTTPS/WSS | `.env` / CLI |
| `R550_AUTOSTART_STACK` | `false` | **實車預設固定** | `r550-orin` 開機只待命控制台不預鎖串口與相機，等預檢通過再啟動 | `.env` |
| `OLLAMA_MODEL` | `qwen3.5:0.8b` | 可調 | 經 Orin Nano 實測最省統一記憶體且推論穩定的輕量多模態模型 | `.env` / ROS 參數 |
| `LLAMA_ARG_CACHE_RAM` | `0` | **實車預設固定** | 關閉 `llama.cpp` 預設最高 8192 MiB Host RAM Prompt Cache，防 Orin 記憶體耗盡 | `.env` |
| `OLLAMA_NUM_PARALLEL` | `1` | **實車預設固定** | 鎖定單一推論 slot，避免預配多倍 KV Cache 空間 | `.env` |
| `OLLAMA_MAX_LOADED_MODELS` | `1` | **實車預設固定** | 強制最多駐留 1 顆模型，防止切換模型時雙模型同時常駐 OOM | `.env` |
| `OLLAMA_CONTEXT_LENGTH` | `2048` | 可調 | 單張 `640 px` 影像＋`128` 輸出 tokens 綽綽有餘，較 `4096` 省半數 Context 記憶體 | `.env` |
| `OLLAMA_KEEP_ALIVE` | `-1` | 可調 | 避免冷啟動後模型馬上被自動卸載，改由網頁按鈕或 API 顯式釋放 | `.env` |
| `/opt/venv` | `/opt/venv`（`numpy<2`） | **容器內固定** | 啟用 `--system-site-packages` 同時提供系統 ROS 2 apt 套件與 pip 套件並綁定 shebang | 映像建置固定 |
