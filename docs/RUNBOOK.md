# R550 純 Docker 操作與部署手冊

純操作與排障速查手冊（JetPack 7.2 宿主準備、Docker `orin`／`sim` 生命週期、硬體預檢、架空首測與常見故障對照）。所有硬體數值與環境變數意義請查閱 [`docs/REFERENCE.md`](REFERENCE.md) 與 [`docs/PHYSICAL_DEFECTS.md`](PHYSICAL_DEFECTS.md)。

---

## 1. JetPack 7.2 宿主機一次性準備（Jetson Orin）

1. 確認宿主已刷為 **NVIDIA JetPack 7.2**（L4T `r39.2` / Ubuntu 24.04 / CUDA `13.2.1`）：
   ```bash
   cat /etc/nv_tegra_release
   ```
2. 確認已安裝 Docker Engine 與 `nvidia-container-toolkit`，並註冊 `nvidia` runtime：
   ```bash
   sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit iw
   sudo nvidia-ctk runtime configure --runtime=docker
   sudo systemctl restart docker
   ```
3. 設定停用 `enable-cuda-compat` CDI hook（見 [PHYSICAL_DEFECTS.md#PHY-16](PHYSICAL_DEFECTS.md#PHY-16)）：
   ```bash
   # 自動 CDI 刷新（重開機持續生效）
   echo "NVIDIA_CTK_CDI_GENERATE_DISABLED_HOOKS=enable-cuda-compat" | sudo tee /etc/nvidia-container-toolkit/nvidia-cdi-refresh.env
   sudo rm -f /var/run/cdi/nvidia.yaml
   sudo systemctl restart nvidia-cdi-refresh.service

   # 手動產生 CDI 規格（需要手動更新 /etc/cdi/nvidia.yaml 時）
   sudo nvidia-ctk cdi generate --disable-hook enable-cuda-compat --output=/etc/cdi/nvidia.yaml
   ```
4. 永久關閉 Wi-Fi 省電模式（防止遙控心跳抖動 `> 0.35 s` 觸發急停）並啟用使用者 `Linger`：
   ```bash
   sudo iw dev wlan0 set power_save off
   sudo loginctl enable-linger "$USER"
   ```

---

## 2. 環境變數設定與平行目錄建置

宿主機的**原始碼倉庫**、平行**執行工作區** `../ws` 與狀態目錄 `../var` 可放置於任意使用者目錄（例如 `~/ros2_racecar`）；容器內固定掛載至 `/srv/projects/{repo,ws,var}`。

```bash
# 複製環境範本；預設對應平行 ../ws 與 ../var，亦可於 .env 自訂宿主路徑
cp .env.example .env

# 建置並背景常駐啟動 r550-orin（自動啟動 :9443 操作控制台與 :9444 唯讀監看台）與 ollama
docker compose --profile orin up -d --build

# 在容器內抽取車載套件至平行 ws 並編譯（自動排除 r550_sim，產生 BUILD_INFO.json）
docker exec -it r550-orin bash -lc "bash /srv/projects/repo/tools/sync_and_build.sh"
```

> `r550-orin` 容器啟動時會自動帶起 `r550_web`（同時監聽 `:9443` 與 `:9444`）。若需於容器內手動啟動或除錯網頁服務，可執行：
> ```bash
> docker exec -it r550-orin bash -lc "source /srv/projects/ws/install/setup.bash && ros2 launch r550_web web.launch.py"
> ```

---

## 3. 模型預先拉取（Ollama 容器）

首次部署或更換預設模型時，於 `ollama` 容器內拉取輕量視覺語言模型（見 [PHYSICAL_DEFECTS.md#PHY-13](PHYSICAL_DEFECTS.md#PHY-13)）：

```bash
docker exec -it r550-ollama ollama pull qwen3.5:0.8b
docker exec -it r550-ollama ollama list
```

---

## 4. 硬體預檢與雙埠網頁／Foxglove 連線

- **硬體預檢**（檢查 `Linger=yes`、Wi-Fi 省電關閉、裝置存在與讀寫權限及 `/proc` 佔用，不直接開啟串口）：
  ```bash
  docker exec -it r550-orin python3 /srv/projects/repo/tools/preflight.py
  # 上車前強制要求硬體皆已接妥：加上 --require-devices
  # 供腳本程式解析：加上 --json
  ```
- **取得操作控制台權杖**（位於宿主 `../var/certs/console_token`）：
  ```bash
  # 於宿主倉庫目錄執行
  cat ../var/certs/console_token
  # 或直接從容器內讀取
  docker exec r550-orin cat /srv/projects/var/certs/console_token
  ```
- **操作控制台（需權杖認證，唯一控車席）**：`http://<Orin_IP>:9443/?k=<token>`（設 `R550_WEB_TLS=true` 可啟用選配 HTTPS，並於登入頁下載 `/ca.crt` 信任自簽憑證）。
- **唯讀監看台（免登入、零控制干擾）**：`http://<Orin_IP>:9444`（檢視車體遙測、即時相機畫面、`stack.log`、Orin 系統資源、ROS 節點狀態與 2D 地圖）。
- **Foxglove Studio 深度 3D 除錯（選配）**：於啟動堆疊時傳入 `launch_foxglove:=true`（預設 `false`），再用桌面／網頁版 Foxglove 連線 `ws://<Orin_IP>:8765`。

---

## 5. 輪胎離地架空首測安全檢查程序（Air Test Checklist）

1. 將車體確實架空（四輪完全離地），先關閉底盤馬達電源開關。
2. 確認 C30D 數據線接於**中間** USB-C 孔（`by-id` `0002`，嚴禁插右側燒錄口），N10P 接於 `0001`。
3. 開啟電源後**靜置車體至少 10 秒**，讓 C30D 完成開機單點陀螺儀歸零（[PHYSICAL_DEFECTS.md#PHY-01](PHYSICAL_DEFECTS.md#PHY-01)）。
4. 執行 `preflight.py --require-devices`，確認回報 `PASS`。
5. 打開 `:9443` **操作控制台**，確認 `BUILD_INFO.json` 版本與電池電壓（`>= 11.0 V`）。
6. 點擊「啟動車載系統」（停用時點擊「關閉車載系統」），檢查車身內無光達異物遮擋警告、靜止時 IMU 偏航角速度穩定趨近 `0`；需要確認畫面語意時可查看「AI 畫面辨識」狀態。
7. 確認頂部「馬達輸出」開關狀態，用 `8-way D-pad` 測試前進／左右滿舵與**放開瞬間（`< 0.35 s`）立即煞車**及 `E-STOP` 急停鍵，確認無誤後始可落地試跑（地面自動繞場由「開始自動跑圈」啟動）。

---

## 6. 本地模擬（Docker `sim`）與容器內測試

```bash
# 啟動本地 Gazebo Harmonic 模擬容器
docker compose --profile sim up -d ollama
docker compose --profile sim run --rm r550-sim

# 容器內執行全套單元測試、連結檢查與設定契約測試
pytest -v tests/test_m0_workspace_and_docs.py
pytest -v src/
pytest -v tests/e2e/test_fullstack_seam.py
python3 tools/check_md_links.py
docker compose --profile sim config >/dev/null
docker compose --profile orin config >/dev/null
```

---

## 7. 現場故障排除速查表

| 症狀 / 錯誤訊息 | 常見根因 | 立即處置 |
|---|---|---|
| 輪子完全不動，顯示 `COMMANDS_DISABLED` | 底盤馬達輸出總開關鎖定（CLI 預設 `false`） | 於 `:9443` 頂部開啟「馬達輸出」開關（架空確認安全後） |
| 輪子不動，顯示 `IDLE_DISARMED` | 總開關已開但未按住 D-pad 或未武裝任務 | 按住 8-way D-pad 或點擊「開始自動跑圈」 |
| 急停無法解除 | 電池仍低於 `10.7 V` 遲滯門檻或底盤回授斷線 | 更換充電池或檢查 C30D 中間 USB-C 連線後再重設 |
| 遙控頓挫「轉、直、轉、直」 | 宿主 Wi-Fi `power_save` 未關閉或訊號過弱 | 於 Orin 執行 `sudo iw dev wlan0 set power_save off` |
| 「AI 畫面辨識」回報逾時或空白 | 模型冷載入含首次推論（`~250 s`）或未拉取模型 | 確認 `timeout_sec >= 300.0` 及 `ollama list` 已拉取 `qwen3.5:0.8b` |
| 黑泡棉窄走道建圖整張歪斜 | 斜射回波扭曲 `slam_toolbox` 掃描匹配 | 確認實車已套用 `use_scan_matching: false` 防漂移組態 |
