# 於純 Docker 容器下分離原始碼倉庫與平行執行工作區及狀態目錄

Status: accepted (updated for pure Docker deployment on JetPack 7.2)

系統全面採用純 Docker 容器化部署（JetPack 7.2 / L4T `r39.2` / Ubuntu 24.04 / CUDA `13.2.1` 實車 `orin` 環境與本地 Gazebo `sim` 環境），捨棄宿主機原生 `systemd` 與主機 Python/ROS 套件管理。容器內固定將**原始碼倉庫**、**執行工作區**（`ws`）與執行期狀態目錄（`var`）分離掛載，並由 `.env` 動態對應宿主路徑；`ws` 僅抽取編譯車載套件（明確排除 `r550_sim`），且驗證邏輯持續封鎖目錄重疊、`/root` 與歷史工作區（`~/ros2_ws`、`~/racecar_ws`），確保環境可重現且不污染版本控制工作樹。
