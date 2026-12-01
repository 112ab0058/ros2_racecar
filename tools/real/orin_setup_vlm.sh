#!/usr/bin/env bash
# ==============================================================================
# 檔案位置：
#   - 專案內：tools/real/orin_setup_vlm.sh
#   - 部署後（Orin）：~/racecar_ws/tools/orin_setup_vlm.sh
#
# 啟動指令（於 Orin 本機或 SSH 終端手動執行，不經由 ROS 自動啟動）：
#   CONFIRM_VLM_SETUP=YES bash ~/racecar_ws/tools/orin_setup_vlm.sh
#
# 這個腳本做什麼：
#   1. 檢查必要前置環境（curl、python3 -m venv、cv2）；若缺少 apt 套件，只列出
#      建議清單請使用者手動確認與安裝，絕不自動執行 apt install。
#   2. 若尚未安裝 Ollama，執行官方安裝腳本。
#   3. 建立 /etc/systemd/system/ollama.service.d/override.conf，設定
#      OLLAMA_CONTEXT_LENGTH=4096 與 OLLAMA_KEEP_ALIVE=-1，並啟用／重啟 ollama。
#   4. 下載 VLM 模型 qwen3-vl:2b-instruct-q8_0。
#   5. 建立 /etc/pip-constraints.txt（鎖定 numpy<2 以維持系統 OpenCV 相容），
#      若 /opt/venv 不存在則以 --system-site-packages 建立，並安裝
#      openai、pillow、gradio。
#
# 怎麼看結果：
#   - 檢查服務狀態：systemctl status ollama
#   - 檢查已下載模型：ollama list（應出現 qwen3-vl:2b-instruct-q8_0）
#   - 檢查 API 就緒：curl -s http://127.0.0.1:11434/api/tags
#   - 檢查 /opt/venv 與 OpenCV/NumPy 版本：
#       /opt/venv/bin/python -c "import cv2, numpy, openai, PIL, gradio; print(numpy.__version__)"
# ==============================================================================
set -euo pipefail

if [ "${CONFIRM_VLM_SETUP:-}" != "YES" ]; then
    echo "已拒絕執行：此腳本會安裝 Ollama、修改 systemd 服務並建立 /opt/venv。"
    echo "請確認後使用以下指令執行："
    echo "  CONFIRM_VLM_SETUP=YES bash $0"
    exit 1
fi

MISSING_APT=()
if ! command -v curl >/dev/null 2>&1; then
    MISSING_APT+=(curl)
fi
if ! python3 -m venv --help >/dev/null 2>&1; then
    MISSING_APT+=(python3-venv)
fi
if ! python3 -c "import cv2" >/dev/null 2>&1; then
    MISSING_APT+=(python3-opencv)
fi

if [ "${#MISSING_APT[@]}" -gt 0 ]; then
    echo "缺少以下系統套件（請先自行確認並手動安裝後再重新執行本腳本）：" >&2
    for pkg in "${MISSING_APT[@]}"; do
        echo "  - $pkg" >&2
    done
    echo "建議指令：" >&2
    echo "  sudo apt update && sudo apt install -y ${MISSING_APT[*]}" >&2
    exit 1
fi

if ! command -v ollama >/dev/null 2>&1; then
    echo "[1/4] 安裝 Ollama ..."
    curl -fsSL https://ollama.com/install.sh | sh
else
    echo "[1/4] 已偵測到 Ollama：$(command -v ollama)"
fi

echo "[2/4] 設定 /etc/systemd/system/ollama.service.d/override.conf ..."
sudo mkdir -p /etc/systemd/system/ollama.service.d
sudo tee /etc/systemd/system/ollama.service.d/override.conf >/dev/null <<'EOF'
[Service]
Environment="OLLAMA_CONTEXT_LENGTH=4096"
Environment="OLLAMA_KEEP_ALIVE=-1"
EOF

sudo systemctl daemon-reload
sudo systemctl enable ollama
sudo systemctl restart ollama

for _ in $(seq 30); do
    if curl -sf http://127.0.0.1:11434/api/tags >/dev/null 2>&1; then
        break
    fi
    sleep 1
done

echo "[3/4] 拉取 qwen3-vl:2b-instruct-q8_0 ..."
ollama pull qwen3-vl:2b-instruct-q8_0

echo "[4/4] 設定 /etc/pip-constraints.txt 與 /opt/venv ..."
printf 'numpy<2\n' | sudo tee /etc/pip-constraints.txt >/dev/null
if [ ! -d /opt/venv ]; then
    sudo python3 -m venv --system-site-packages /opt/venv
fi
sudo /opt/venv/bin/pip install -c /etc/pip-constraints.txt openai pillow gradio

echo
echo "=== VLM 環境安裝完成 ==="
echo "檢查服務：systemctl status ollama"
echo "檢查模型：ollama list"
echo "檢查套件：/opt/venv/bin/python -c \"import cv2, numpy, openai, PIL, gradio; print(numpy.__version__)\""
