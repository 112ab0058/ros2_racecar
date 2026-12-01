# Project Instructions

新對話先讀 `docs/STATUS.md`（唯一的目前狀態），再依工作內容選規則：

- 模擬線（`src/wro2026_sim`）：照 `docs/sim/SPEC.md`。
- 實車線（`src/wro2026_base_r550` 等非模擬 package）：照 `CLAUDE.md`。

模擬線的規則（原規則保留，路徑已更新）：

- 以目前 working tree、`docs/STATUS.md` 與 controller SHA 為準。
- 不得重新執行已完成的歷史 Phase。
- 遵守 `docs/sim/SPEC.md` 的效能限制、增量分析及 Level 0/1/2 制度。
- 未經使用者確認目前狀態前，不得修改程式或執行 simulation。

歷史 Phase 的狀態與證據摘要已封存在 `docs/archive/sim_phases/`（`CURRENT_STATE.md`、`TEST_EVIDENCE.md`、`NEXT_PROMPT.md`），需要背景時才讀。

## Agent skills

### Issue tracker

Issues and specs live as GitHub issues in `112ab0058/ros2_racecar` via the `gh` CLI. See `docs/agents/issue-tracker.md`.

### Triage labels

Default five canonical labels (`needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`). See `docs/agents/triage-labels.md`.

### Domain docs

Single-context (`GLOSSARY.md` + `docs/adr/` at repo root, created lazily). See `docs/agents/domain.md`.
