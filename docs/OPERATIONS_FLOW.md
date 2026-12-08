# R550 系統運作流程與狀態轉移

本文件描述系統從開機待命、硬體佔用預檢、**邊跑邊建**自主**繞場任務**、**視覺事件狀態**介入到**安全閘**緊急煞車與模型卸載之端到端運作流程。

## 1. 開機待命、硬體預檢與堆疊生命週期

```mermaid
flowchart TD
    BOOT["開機啟動 r550-ros2-console.service<br/>(:9443, ROS_DOMAIN_ID=10, AUTOSTART=false)"]
    WAIT["統一控制台線上待命<br/>不佔用串口與相機"]
    REQ["操作員於控制台點擊「啟動 ROS 堆疊」"]
    PRE["執行 preflight.py 預檢<br/>logind Linger=yes / Wi-Fi power_save / /proc fd 佔用"]
    BUSY["回報明確佔用程序 PID/名稱<br/>拒絕強開硬體"]
    UP["依 var/config/overrides.yaml 參數啟動 L1–L4 + VLM<br/>(r550_vlm 預設 paused=true)"]
    STOP["操作員點擊「關閉全部節點」<br/>終止子程序群組並完全釋放串口與相機"]

    BOOT --> WAIT --> REQ --> PRE
    PRE -->|"裝置被其他程序佔用"| BUSY --> WAIT
    PRE -->|"預檢通過"| UP --> STOP --> WAIT
```

## 2. 任務狀態機與滾動目標繞場流程

依 [ADR-0003](adr/0003-online-slam-rolling-goal-lap-navigation.md)，系統常駐執行**邊跑邊建**（`inf_is_valid: false` 保留近距深色牆面記憶），**任務狀態機**維護四個外層模式與 `AUTONOMOUS` 內層子狀態：

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> TELEOP: /ws/control teleop (按住死人開關)
    TELEOP --> IDLE: 放開停止 (< 0.35s 歸零)
    IDLE --> AUTONOMOUS: POST /api/mission/arm (/mission/set_mode)

    state AUTONOMOUS {
        [*] --> START_INIT
        START_INIT --> CRUISE_LAP: 地圖就緒 & 方向確認 & 清空代價地圖
        CRUISE_LAP --> PASS_RED_RIGHT: 偵測紅色目標 (第二階段)
        PASS_RED_RIGHT --> CRUISE_LAP: 目標通過
        CRUISE_LAP --> PASS_GREEN_LEFT: 偵測綠色目標 (第二階段)
        PASS_GREEN_LEFT --> CRUISE_LAP: 目標通過
        CRUISE_LAP --> PARK_PINK: 達目標圈數且偵測粉紅區 (第二階段)
        PARK_PINK --> FINISH_STOP: 停妥入區
        CRUISE_LAP --> FINISH_STOP: 達目標圈數 (無粉紅模式)
    }

    AUTONOMOUS --> IDLE: FINISH_STOP 停回起點或 POST /api/mission/stop
    IDLE --> ESTOP: 急停 / 安全故障
    TELEOP --> ESTOP: 急停 / 回授斷訊 / 低電壓
    AUTONOMOUS --> ESTOP: 急停 / 安全故障 / Nav2 逾時卡死
    ESTOP --> IDLE: 操作員明確重置且安全條件恢復
```

## 3. 安全閘仲裁與 VLM 卸載保護

```mermaid
flowchart LR
    T["手動 /cmd_vel_teleop<br/>(WebSocket <0.35s 死人開關)"] --> GATE
    N["自動 /cmd_vel_nav<br/>(WebSocket <0.5s 連線心跳)"] --> GATE
    AUTH["安全授權心跳 & E-STOP"] --> GATE
    FB["C30D 24-byte 回授 + ScanStill<br/>(電壓濾波遲滯 / ZUPT)"] --> GATE

    GATE{"安全閘 Safety Gate<br/>1. 未授權 / ESTOP?<br/>2. 回授斷訊 >0.5s?<br/>3. 濾波低電壓 <10.5V?<br/>4. 指令逾時 >0.3s 或 NaN?"}
    GATE -->|"任一觸發"| ZERO["略過斜率立即送 (0, 0) 煞車幀"]
    GATE -->|"通過"| AKM["曲率保持加減速 + 左右最小半徑夾限<br/>|vx| < 0.02 m/s 強制 wz = 0"]
    AKM --> TX["11-byte C30D 控制封包 (20 Hz)"]

    UNLOAD["POST /api/vlm/unload -> /vlm/unload_model"] --> PAUSE["先設 r550_vlm paused=true"] --> KEEPALIVE["POST /api/generate keep_alive: 0<br/>釋放統一記憶體 (離線不影響控制)"]
```
