# 於純 Docker 容器下分離原始碼倉庫與平行執行工作區及狀態目錄

Status: accepted (updated for pure Docker deployment on JetPack 7.2)

系統全面採用純 Docker 容器化部署（JetPack 7.2 / L4T `r39.2` / Ubuntu 24.04 / CUDA `13.2.1` 實車 `orin` 環境與本地 Gazebo `sim` 環境）。宿主端的**原始碼倉庫**、**執行工作區**（`../ws`）與執行期狀態目錄（`../var`）可放置於任意使用者目錄（例如 `~/ros2_racecar`），由 `.env` 動態對應宿主路徑；容器內固定將三者分離掛載至 `/srv/projects/{repo,ws,var}`。`ws` 僅抽取編譯車載套件（排除 `r550_sim`），並持續驗證目錄互不重疊，確保環境可重現且不污染版本控制工作樹。
