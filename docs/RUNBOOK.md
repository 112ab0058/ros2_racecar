# R550 系統操作與部署手冊

純操作與指令速查手冊（平行目錄部署、`systemd` 共存設定、硬體預檢、架空安全驗證與 Docker `sim`／`orin` 指令）。

## 1. 原生 Ubuntu 24.04 + ROS 2 Jazzy 安裝清單

```bash
sudo apt-get update && sudo apt-get install -y --no-install-recommends \
  python3-colcon-common-extensions python3-venv python3-dev \
  usbutils v4l-utils iw lsof \
  ros-jazzy-ros-base ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization ros-jazzy-usb-cam \
  ros-jazzy-image-transport ros-jazzy-compressed-image-transport \
  ros-jazzy-rmw-fastrtps-cpp ros-jazzy-robot-state-publisher ros-jazzy-xacro

# 建立 --system-site-packages 虛擬環境並鎖定 numpy<2（不使用 cv_bridge 或 gradio）
printf 'numpy<2\n' | sudo tee /etc/pip-constraints.txt
sudo python3 -m venv --system-site-packages /opt/venv
sudo PIP_CONSTRAINT=/etc/pip-constraints.txt /opt/venv/bin/pip install \
  fastapi "uvicorn[standard]" websockets openai pillow pyyaml cryptography pyserial pytest httpx "numpy<2"
```

## 2. 平行目錄初始化與抽取建置

依 [ADR-0001](adr/0001-sibling-runtime-workspace-and-var-under-srv.md)，將**原始碼倉庫**、**執行工作區**與 `var` 分離於 `/srv/projects`（嚴禁設於 `$HOME`、`/home/*` 或 `/root`）：

```bash
sudo mkdir -p /srv/projects/wro_r550-ros2-racecar /srv/projects/ws /srv/projects/var
sudo chown -R "$USER:$USER" /srv/projects

# 僅抽取確認（不執行 colcon build）
bash /srv/projects/wro_r550-ros2-racecar/tools/sync_and_build.sh --stage-only

# Fast-Forward 拉取最新程式並重新抽取編譯（自動排除 r550_sim）
bash /srv/projects/wro_r550-ros2-racecar/tools/sync_and_build.sh --pull
```

建置完成後會生成 `/srv/projects/ws/BUILD_INFO.json`（記錄 `branch`、`commit`、`dirty`、`built_at`、`packages`）與 `/srv/projects/var/{certs,config,maps,bags,logs}`。

## 3. `systemd` 服務、Linger 與 Wi-Fi 省電設定

```bash
# 安裝獨立控制台服務（port 9443, ROS_DOMAIN_ID=10, R550_AUTOSTART_STACK=false）
sudo cp /srv/projects/wro_r550-ros2-racecar/tools/systemd/r550-ros2-console.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now r550-ros2-console.service

# 必須啟用 logind Linger，避免 SSH 登出 10 秒後 RemoveIPC 清除 /dev/shm FastDDS 共享記憶體
sudo loginctl enable-linger "$USER"
loginctl show-user "$USER" -p Linger

# 關閉無線網卡省電模式（將 wlan0 換成實際網卡名稱）
sudo iw dev wlan0 set power_save off
iw dev wlan0 get power_save
```

## 4. 硬體佔用預檢

啟動 ROS 堆疊前執行預檢（檢查 `Linger=yes`、Wi-Fi 省電關閉、以及 C30D／N10P／C70 裝置是否正被其他程序開啟）：

```bash
python3 /srv/projects/wro_r550-ros2-racecar/tools/preflight.py --json
```

## 5. 架空實車首測安全檢查程序（輪胎離地）

1. 將車體確實架空（四輪完全離地），先確認底盤馬達電源開關處於關閉狀態。
2. 確認 C30D 數據線接於**中間** USB-C 孔（`/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00`），N10P 接於 `0001`。
3. 開啟電源後**靜置車體至少 10 秒**，讓 C30D 完成開機單點陀螺儀歸零。
4. 執行 `python3 tools/preflight.py`，確認回報 `PASS` 且無其他程序佔用串口或 `/dev/video0`。
5. 打開**統一控制台**（`https://<Orin_IP>:9443/?k=<token>`），確認 `BUILD_INFO.json` 版本與電池電壓（`>= 11.0 V`）。
6. 啟動堆疊後檢查 `/diagnostics` 無光達車體內異物遮擋警告、靜止時 IMU 偏航角速度穩定趨近 `0`。
7. 切換至 `TELEOP` 分頁測試按住前進／左右滿舵與**放開瞬間（`< 0.35 s`）立即煞車**及全站急停鍵，確認無誤後始可落地試跑。

## 6. Docker `sim` 與 `orin` 備援指令

```bash
# 本地 sim 環境（Gazebo Harmonic + Ollama）
docker compose --profile sim build
docker compose --profile sim up -d ollama
docker compose --profile sim run --rm r550-sim

# Orin 原生異常時之容器備援（runtime 階段 + host 網路 + /dev + 平行 var）
docker compose --profile orin up -d r550-orin
```

## 7. 開發測試與文件檢查

```bash
pytest -v tests/test_m0_workspace_and_docs.py
pytest -v src/
pytest -v tests/e2e/test_fullstack_seam.py
python3 tools/check_md_links.py
ros2 launch r550_bringup real_stack.launch.py --show-args
docker compose --profile sim config >/dev/null
docker compose --profile orin config >/dev/null
```
