# R550 分層系統架構

本系統依 [ADR-0002](adr/0002-four-layer-control-hierarchy-and-bottom-safety-gate.md) 嚴格切分為四層單向控制階層（L4 → L3 → L2 → L1）與兩個平級旁路（**統一控制台**與**視覺語言旁路**）。各套件之間**絕對禁止**直接 `import` 彼此內部 Python 模組或 C++ 標頭，一律透過 `r550_msgs`、標準 ROS 2 Topic／Service／Action、Parameter Service 與 `ament_index` 資源清單協作。

## 分層職責與通訊方向圖

```mermaid
flowchart TB
    subgraph Sidecars["平級旁路（不直接接管路徑規劃）"]
        WEB["統一控制台 r550_web (:9443)<br/>遙控授權 / 急停 / Schema 調參 / 堆疊管理"]
        VLM["視覺語言旁路 r550_vlm<br/>唯讀觀察 / OpenAI -> Ollama"]
    end

    subgraph L4["L4 任務決策層"]
        MIS["任務狀態機 r550_mission<br/>IDLE / TELEOP / AUTONOMOUS / ESTOP<br/>滾動前視目標 & 視覺事件狀態"]
    end

    subgraph L3["L3 導航規劃層"]
        NAV["阿克曼 Nav2 (r550_navigation)<br/>SmacPlannerHybrid (DUBIN) + RPP"]
    end

    subgraph L2["L2 感知與融合層"]
        SLAM["EKF + 邊跑邊建 slam_toolbox<br/>/odometry/filtered, /map, map->odom"]
        VIS["第二階段可插拔預留<br/>r550_hsv / r550_fusion"]
    end

    subgraph L1["L1 硬體驅動與安全閘層"]
        GATE["安全閘 & 底盤驅動 r550_base<br/>仲裁 /cmd_vel_teleop 與 /cmd_vel_nav<br/>ZUPT + ScanStill / 急停 / 曲率夾限"]
        SENS["r550_lidar (N10P) & usb_cam (C70)<br/>/scan (480束), /camera/image/compressed"]
    end

    WEB -->|"授權心跳 & /cmd_vel_teleop & 模式服務"| MIS
    WEB -->|"安全授權 & /cmd_vel_teleop"| GATE
    WEB -.->|"Parameter Service (ament_index Schema)"| L4
    WEB -.->|"Parameter Service"| L3
    WEB -.->|"Parameter Service"| L2
    WEB -.->|"Parameter Service"| L1
    WEB -.->|"/vlm/unload_model"| VLM

    MIS -->|"Nav2 Action 滾動目標"| NAV
    SLAM -->|"/map, /odometry/filtered"| NAV
    SLAM -->|"/map, TF"| MIS
    VIS -.->|"ColorDetectionArray (/perception/targets)"| MIS

    NAV -->|"/cmd_vel_nav"| GATE
    SENS -->|"/scan"| SLAM
    SENS -->|"/scan (ScanStill)"| GATE
    SENS -->|"/camera/image/compressed (唯讀)"| VLM
    SENS -.->|"/camera/image/compressed"| VIS
```

## 核心架構不變量

1. **最高優先權安全閘 (Safety Gate)**：位於致動器正上方（`r550_base` 與 `r550_sim` 共用同一仲裁契約），依序強制檢查急停鎖定、授權逾時、回授斷訊、濾波遲滯低電壓與阿克曼不原地旋轉幾何約束。
2. **單一 TF 擁有權**：`r550_base` 關閉直接發布 `odom -> base_link`，由 `EKF` 單一發布 `odom -> base_link`（30 Hz），並由常駐**邊跑邊建** `slam_toolbox` 單一發布 `map -> odom`。
3. **統一影像與零 `cv_bridge` 鐵律**：相機由官方 `ros-jazzy-usb-cam` 發布 `/camera/image/compressed`，**統一控制台**、**視覺語言旁路**與未來視覺套件一律以 Pillow／NumPy 處理壓縮影像，零 `cv_bridge` 與零 `gradio` 依賴。
4. **平行目錄與實車邊界**：[ADR-0001](adr/0001-sibling-runtime-workspace-and-var-under-srv.md) 規定**原始碼倉庫**與**執行工作區**（`ws`）及狀態目錄（`var`）分離，模擬套件 `r550_sim` 絕不進入車載 `ws`，且 `/sim/ground_truth` 嚴禁回接任何控制或定位輸入。
5. **唯讀旁路與宣告式擴充**：依 [ADR-0004](adr/0004-schema-driven-web-console-and-readonly-vlm-sidecar.md)，`r550_vlm` 預設暫停且永不輸出運動指令；各套件透過 `settings_schema.yaml` 自動向**統一控制台**註冊調參介面。
