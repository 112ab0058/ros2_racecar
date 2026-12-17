# R550 開發規範與子代理實作指南

本指南為所有在本倉庫撰寫程式碼或重構模組的代理（Subagents）與開發者之統一工程契約，確保產出維持**可維護、好讀、嚴格解耦、可追溯物理真相**的單一風格。

---

## 1. 架構解耦與模組分層

1. **Pure Core / Thin ROS Shell**：
   - 核心演算法、狀態機、通訊協定解析、幾何計算與資料結構（例如 `safety_gate.py`、`zupt.py`、`state_machine.py`、`rolling_goal.py`、`detector.py`）必須寫成**零 `rclpy`、零硬體驅動、零網路 I/O** 的純 Python 模組。
   - 外層 ROS `Node` 只負責訂閱／發布 Topic、提供 Service／Action、參數驗證與執行緒鎖轉接，讓核心邏輯可在無 DDS 環境下以毫秒級 `pytest` 黑箱測試。
2. **零跨套件內部 `import`**：
   - `src/` 下各業務套件之間嚴禁直接匯入彼此內部 Python 模組或 C++ 標頭。
   - 跨套件協作一律透過 `r550_msgs`、標準 ROS 2 Topic／Service／Action、Parameter Service 與 `ament_index` `settings_schema.yaml`。
3. **同一種操作只留唯一實作**：
   - 不得為同一功能維護多套重複 UI 表單、重複計算邏輯或重複啟動路徑；發現重複時應收斂為單一權威介面。
4. **影像與推論邊界**：
   - 影像管線一律使用 `sensor_msgs/CompressedImage` + Pillow/NumPy（`numpy<2`），嚴禁引入 `cv_bridge` 或 `gradio`。
   - **視覺語言旁路**（`r550_vlm`）與**唯讀監看台**（`:9444`）嚴禁發布任何控制指令或介入運動決策；VLM 推論固定走標準 OpenAI 相容介面（`/v1/chat/completions`）。

---

## 2. 程式碼風格與型別防呆

- **函式與巢狀深度**：保持函式單一職責與淺層巢狀，優先使用 early return；對變體採用查表或統一資料結構，避免堆疊 `if/elif` 特例。
- **嚴格型別檢查（Python `bool` 陷阱）**：Python 中 `isinstance(True, int)` 為 `True`。驗證參數或 JSON 欄位為整數／數值時，必須顯式排除布林（`isinstance(v, int) and not isinstance(v, bool)`）並檢查 `math.isfinite`。
- **檔案與路徑安全**：原子寫入重要憑證／設定檔；絕不將路徑硬編碼為 `$HOME`、`/home/*` 或 `/root`；任何環境預設值優先從環境變數或 `.env` 讀取並附清楚意義。

---

## 3. 註解規範：`Why` 與 `# Ref:` 雙向來源追蹤

1. **直白程式不寫廢話註解**：不要複述程式碼字面已經寫出的動作（what）。
2. **複雜邏輯與防呆必寫 `Why`**：凡涉及非直覺狀態轉換、併發鎖定順序、硬體時序邊界、異常回退或實車踩坑保護，必須以簡潔註解說明 **為什麼（Why）這樣寫與拿掉會發生什麼事**。
3. **具名常數與 `# Ref:` 來源標記（強制）**：
   - 嚴禁在程式碼或設定檔中散落未命名的物理／環境「神秘數字」（例如 `0.036`、`0.1045`、`0.315`、`180.0`、`168:181,184:222`）。
   - 一律抽取為語意清楚的具名常數，並在該常數或 YAML 欄位旁附上可機械檢索的來源標記：
     ```python
     # Ref: docs/REFERENCE.md#HW-GEOM (rear axle to chassis geometric center offset)
     REAR_AXLE_TO_CHASSIS_CENTER_M = 0.1045

     # Ref: docs/PHYSICAL_DEFECTS.md#PHY-12 (Orin Nano cold-load takes ~133s)
     ORIN_VLM_COLD_LOAD_TIMEOUT_SEC = 180.0
     ```
     ```yaml
     # Ref: docs/PHYSICAL_DEFECTS.md#PHY-08 (disable scan matching on dark foam to prevent 9-13 deg/lap drift)
     use_scan_matching: false
     ```
   - 當未來修改 [docs/REFERENCE.md](../../docs/REFERENCE.md) 或 [docs/PHYSICAL_DEFECTS.md](../../docs/PHYSICAL_DEFECTS.md) 任一數據時，開發者可用 `grep "REFERENCE.md#<ID>"` 或 `grep "PHY-xx"` 瞬間找出全倉所有相關常數並同步修正。

---

## 4. 宣告式參數 Schema、文件同步與測試契約

- **動態參數調校**：凡新增需要現場調整的 ROS 參數，同步於套件 `config/settings_schema.yaml` 宣告並透過 `resource/r550_settings_schema` 註冊，勿在網頁前端另寫死重複表單。
- **黑箱 Seam 測試**：測試只驗證公開介面（CLI／檔案輸出、HTTP/WebSocket 契約、ROS Topic/Service/TF、純 Python 狀態機 `step()` 輸入輸出），不耦合私有函式。
- **文件分工紀律**：
  - 索引與入門文件（`README.md`、`docs/RUNBOOK.md`）**不抄寫**易過期的內部狀態細節，以程式碼為唯一真相；
  - 硬體／環境變動更新 [docs/REFERENCE.md](../../docs/REFERENCE.md) 並核對所有 `# Ref:`；
  - 新發現的物理世界缺陷立即依範本追加至 [docs/PHYSICAL_DEFECTS.md](../../docs/PHYSICAL_DEFECTS.md)；
  - 修改任何文件連結後必跑 `python3 tools/check_md_links.py` 確認 `0 ERROR`。
