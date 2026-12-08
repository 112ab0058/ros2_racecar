#!/usr/bin/env bash
# ==============================================================================
# 檔案位置：
#   - 專案／Orin Git 倉庫內：tools/real/orin_git_build.sh
#     （例如：~/ros2_racecar_git/tools/real/orin_git_build.sh）
#   - 部署後亦會同步一份至：~/racecar_ws/tools/orin_git_build.sh
#     （從該處執行時請加上 --repo ~/ros2_racecar_git）
#
# 啟動指令（於 Orin 本機或 SSH 終端執行）：
#   - 直接從目前檢出分支抽出實車／VLM 套件並建置：
#       bash ~/ros2_racecar_git/tools/real/orin_git_build.sh
#   - 先 git pull --ff-only 再抽出並建置：
#       bash ~/ros2_racecar_git/tools/real/orin_git_build.sh --pull
#   - 自訂工作區或僅抽出暫存（不執行 colcon build）：
#       bash ~/ros2_racecar_git/tools/real/orin_git_build.sh [--ws ~/racecar_ws] [--stage-only]
#
# 這個腳本做什麼：
#   1. 讀取 tools/real/orin_build.sh --list-pkgs 取得唯一實車＋VLM 套件清單
#      （自動排除 wro2026_sim、文件與 __pycache__）。
#   2. 檢查目標工作區安全性：禁止覆寫 ~/ros2_ws（舊 driver 備份），
#      亦禁止目標工作區與 Git 倉庫重疊或互相包含。
#   3. 若指定 --pull，先在 Git 倉庫執行 git pull --ff-only，再 exec 重新載入
#      更新後的腳本，確保新版本抽出邏輯立即生效。
#   4. 將所需套件與 tools/real 暫存至 $WS/.deploy，交由 orin_build.sh 清除舊的
#      src/<pkg>、build/<pkg>、install/<pkg>，同步 $WS/tools/ 並掛入 /opt/venv
#      執行 colcon build。
#   5. 將本次建置的 Git 分支、commit SHA 與工作樹狀態寫入 $WS/DEPLOYED_COMMIT。
#
# 怎麼看結果：
#   - 終端機最後顯示 Built: ... 與 Deployed Git commit: ... 即代表成功。
#   - 查看目前工作區建置的 Git 版本：cat ~/racecar_ws/DEPLOYED_COMMIT
#   - 確認抽出的套件清單：ls ~/racecar_ws/src（應為 9 個實車／VLM 套件，不含 wro2026_sim）
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_REPO="$(cd "$SCRIPT_DIR/../.." && pwd)"

REPO_ROOT="$DEFAULT_REPO"
WS="${WS:-$HOME/racecar_ws}"
DO_PULL=0
STAGE_ONLY=0

usage() {
    cat <<'EOF'
Usage: orin_git_build.sh [OPTIONS]

從 Orin 上的 Git 倉庫抽出實車與 VLM 套件至獨立 colcon 工作區並執行建置。

Options:
  --pull         先執行 git pull --ff-only，再抽出並建置
  --ws <dir>     指定目標 colcon 工作區（預設：$HOME/racecar_ws）
  --repo <dir>   指定 Git 倉庫根目錄（預設：腳本上兩層目錄）
  --stage-only   僅抽出與同步 tools，不執行 colcon build（測試／檢查用）
  -h, --help     顯示此說明並結束
EOF
}

norm_path() {
    local p="$1"
    if command -v cygpath >/dev/null 2>&1; then
        p="$(cygpath -u "$p")"
    fi
    realpath -m "$p"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --pull)
            DO_PULL=1
            shift
            ;;
        --ws)
            if [ $# -lt 2 ] || [ -z "${2:-}" ]; then
                echo "錯誤：--ws 需要提供目錄路徑" >&2
                exit 2
            fi
            WS="$2"
            shift 2
            ;;
        --repo)
            if [ $# -lt 2 ] || [ -z "${2:-}" ]; then
                echo "錯誤：--repo 需要提供 Git 倉庫路徑" >&2
                exit 2
            fi
            REPO_ROOT="$2"
            shift 2
            ;;
        --stage-only)
            STAGE_ONLY=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "錯誤：未知參數 $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [ ! -f "$REPO_ROOT/tools/real/orin_build.sh" ] || [ ! -d "$REPO_ROOT/src" ]; then
    echo "錯誤：找不到有效的 Git 倉庫來源：$REPO_ROOT" >&2
    echo "請從 Git 倉庫目錄直接執行，例如：" >&2
    echo "  bash ~/ros2_racecar_git/tools/real/orin_git_build.sh" >&2
    echo "或明確指定 --repo <Git 倉庫路徑>，例如：" >&2
    echo "  bash ~/racecar_ws/tools/orin_git_build.sh --repo ~/ros2_racecar_git" >&2
    if [ -f "$WS/DEPLOYED_COMMIT" ]; then
        HINT_REPO="$(sed -n 's/^repo=//p' "$WS/DEPLOYED_COMMIT" | head -n 1 || true)"
        if [ -n "$HINT_REPO" ]; then
            echo "提示：上次建置紀錄的倉庫位置為：$HINT_REPO" >&2
        fi
    fi
    exit 1
fi

REPO_REAL="$(norm_path "$REPO_ROOT")"
WS_REAL="$(norm_path "$WS")"
LEGACY_REAL="$(norm_path "$HOME/ros2_ws")"

if [ "$WS_REAL" = "$LEGACY_REAL" ] || [[ "$WS_REAL" == "$LEGACY_REAL/"* ]]; then
    echo "錯誤：禁止將目標工作區設在舊 driver 備份目錄 $LEGACY_REAL" >&2
    exit 1
fi

if [ "$WS_REAL" = "$REPO_REAL" ] || [[ "$WS_REAL" == "$REPO_REAL/"* ]] || [[ "$REPO_REAL" == "$WS_REAL/"* ]]; then
    echo "錯誤：目標工作區 ($WS_REAL) 不得與 Git 倉庫 ($REPO_REAL) 重疊或互相包含" >&2
    exit 1
fi

if [ "$DO_PULL" -eq 1 ]; then
    if ! git -C "$REPO_REAL" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        echo "錯誤：$REPO_REAL 不是有效的 Git 工作樹，無法執行 --pull" >&2
        exit 1
    fi
    echo "[1/3] git pull --ff-only ($REPO_REAL)"
    git -C "$REPO_REAL" pull --ff-only
    FORWARD_ARGS=(--repo "$REPO_REAL" --ws "$WS_REAL")
    if [ "$STAGE_ONLY" -eq 1 ]; then
        FORWARD_ARGS+=(--stage-only)
    fi
    exec bash "$REPO_REAL/tools/real/orin_git_build.sh" "${FORWARD_ARGS[@]}"
fi

mapfile -t PKGS < <(bash "$REPO_REAL/tools/real/orin_build.sh" --list-pkgs)
if [ "${#PKGS[@]}" -eq 0 ]; then
    echo "錯誤：無法從 $REPO_REAL/tools/real/orin_build.sh 取得套件清單" >&2
    exit 1
fi

for p in "${PKGS[@]}"; do
    p="${p%$'\r'}"
    if [ "$p" = "wro2026_sim" ]; then
        echo "錯誤：安全檢查失敗，套件清單不可包含 wro2026_sim" >&2
        exit 1
    fi
    if [ ! -d "$REPO_REAL/src/$p" ]; then
        echo "錯誤：倉庫缺少套件目錄 $REPO_REAL/src/$p" >&2
        exit 1
    fi
done

STAGE="$WS_REAL/.deploy"
echo "[1/2] 從 $REPO_REAL 抽出 ${#PKGS[@]} 個實車／VLM 套件至 $WS_REAL"
mkdir -p "$WS_REAL"
rm -rf "$STAGE"
mkdir -p "$STAGE/src" "$STAGE/tools"
cp -a "$REPO_REAL/tools/real" "$STAGE/tools/real"
for p in "${PKGS[@]}"; do
    p="${p%$'\r'}"
    cp -a "$REPO_REAL/src/$p" "$STAGE/src/$p"
done

find "$STAGE" -type d -name __pycache__ -prune -exec rm -rf {} +
find "$STAGE" -type f -name '*.pyc' -delete

echo "[2/2] 執行 orin_build.sh（ws=$WS_REAL, stage_only=$STAGE_ONLY）"
WS="$WS_REAL" SKIP_COLCON="$STAGE_ONLY" bash "$STAGE/tools/real/orin_build.sh"

COMMIT_SHA="unknown"
SHORT_SHA="unknown"
BRANCH="unknown"
TREE_STATE="unknown"
if git -C "$REPO_REAL" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    COMMIT_SHA="$(git -C "$REPO_REAL" rev-parse HEAD 2>/dev/null || echo unknown)"
    SHORT_SHA="$(git -C "$REPO_REAL" rev-parse --short HEAD 2>/dev/null || echo unknown)"
    BRANCH="$(git -C "$REPO_REAL" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
    if [ -z "$(git -C "$REPO_REAL" status --porcelain 2>/dev/null || true)" ]; then
        TREE_STATE="clean"
    else
        TREE_STATE="dirty"
    fi
fi
BUILT_AT="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

cat > "$WS_REAL/DEPLOYED_COMMIT" <<EOF
commit=$COMMIT_SHA
short_commit=$SHORT_SHA
branch=$BRANCH
tree=$TREE_STATE
repo=$REPO_REAL
built_at=$BUILT_AT
EOF

echo "Deployed Git commit: $BRANCH @ $SHORT_SHA ($TREE_STATE) -> $WS_REAL/DEPLOYED_COMMIT"
