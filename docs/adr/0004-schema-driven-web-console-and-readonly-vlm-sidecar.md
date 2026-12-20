# 雙 Port 讀寫分離網頁服務、宣告式調參與唯讀視覺語言旁路

Status: accepted (updated for pure Docker dual-port architecture)

人機介面由單一 `r550_web` 程序（`r550-orin` 容器啟動時自動拉起並常駐待命，維持 `R550_AUTOSTART_STACK=false` 不預鎖串口與相機）同時提供雙連接埠讀寫隔離：**操作控制台**（`:9443`，預設 HTTP/WS、設 `R550_WEB_TLS=true` 可啟用選配 HTTPS，需權杖驗證並持有唯一控車授權心跳、極簡 8-way D-pad 與 `ament_index` `settings_schema.yaml` 動態調參）與**唯讀監看台**（`:9444`，免登入、預設 HTTP/WS，共享同一 `RosBridge` 遙測快取，提供即時相機畫面、`stack.log` 檢視、主機資源、地圖與 ROS 健康觀測，零控制心跳與零寫入權限）。全系統影像統一採用 `sensor_msgs/CompressedImage`（零 `cv_bridge`、零 `gradio`），**視覺語言旁路**（`r550_vlm`）透過 OpenAI 相容介面連線至獨立推論容器（目前為 Ollama，未來可無痛替換為 `llama-server`），絕不介入運動控制。
