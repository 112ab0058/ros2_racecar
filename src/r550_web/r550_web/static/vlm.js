// Read-only VLM Sidecar tab: live + 50-item history, quick enable/pause toggle,
// model unload, and declarative /r550_vlm schema controls (single source of truth).

import { bindSchemaActions, escHtml, renderField } from "./schema_form.js";

const VLM_NODE = "/r550_vlm";

export function initVlmTab(container, ctx) {
  container.innerHTML = `
    <div class="card">
      <div class="row" style="justify-content:space-between;">
        <h3 style="margin:0;">AI 畫面辨識 (r550_vlm)</h3>
        <div class="row">
          <button id="vlm-reload" class="btn" type="button">重新整理參數</button>
          <button id="vlm-toggle-paused" class="btn btn-primary" type="button">啟用辨識</button>
          <button id="vlm-unload" class="btn btn-warn" type="button">卸載模型</button>
        </div>
      </div>
      <div class="mono" style="margin-top:6px;color:var(--muted);">提示：首次啟用需冷載入模型至 GPU（約 2–4 分鐘），完成後每張推論約 1–3 秒。</div>
      <div id="vlm-msg" class="mono" style="margin-top:6px;"></div>
    </div>

    <div class="card" id="vlm-schema-card">
      <div class="mono">載入辨識參數中...</div>
    </div>

    <div class="card">
      <h3>最新推論 &amp; 歷史紀錄 (最多 50 筆)</h3>
      <div id="vlm-list"></div>
    </div>
  `;

  const msgEl = container.querySelector("#vlm-msg");
  const listEl = container.querySelector("#vlm-list");
  const toggleBtn = container.querySelector("#vlm-toggle-paused");
  const schemaCard = container.querySelector("#vlm-schema-card");

  let currentPaused = true;
  let vlmGroup = null;

  function updateToggleButton(paused) {
    currentPaused = Boolean(paused);
    toggleBtn.textContent = currentPaused ? "啟用辨識" : "暫停辨識";
    toggleBtn.className = currentPaused ? "btn btn-success" : "btn btn-primary";
    const pausedInput = schemaCard.querySelector('[data-field="paused"]');
    if (pausedInput) {
      pausedInput.checked = currentPaused;
    }
  }

  async function loadVlmSchema() {
    try {
      const data = await ctx.api("GET", "/api/settings/schema");
      vlmGroup = (data.groups || []).find((g) => g.node === VLM_NODE) || null;
      if (!vlmGroup) {
        schemaCard.innerHTML = '<div class="mono">找不到 /r550_vlm 參數設定 Schema。</div>';
        return;
      }
      schemaCard.innerHTML = `
        <div class="row" style="justify-content:space-between;">
          <h3 style="margin:0;">${escHtml(vlmGroup.title)} <span class="mono">(${escHtml(vlmGroup.node)})</span></h3>
          <span class="chip ${vlmGroup.node_online ? "good" : ""}">${vlmGroup.node_online ? "在線" : "離線"}</span>
        </div>
        ${(vlmGroup.fields || []).map(renderField).join("")}
        <div class="row" style="margin-top:10px;">
          <button class="btn btn-primary" data-act="apply" type="button">套用 (本次執行)</button>
          <button class="btn btn-success" data-act="save" type="button">儲存為預設</button>
          <button class="btn btn-warn" data-act="reset" type="button">還原出廠預設</button>
        </div>
      `;
      const pausedField = (vlmGroup.fields || []).find((f) => f.name === "paused");
      if (pausedField) {
        updateToggleButton(pausedField.value ?? pausedField.default ?? true);
      }
      bindSchemaActions(schemaCard, vlmGroup, ctx, msgEl, {
        onApply: (res, values) => {
          if (res.ok && Object.prototype.hasOwnProperty.call(values, "paused")) {
            updateToggleButton(values.paused);
          }
        },
        onReload: loadVlmSchema,
      });
    } catch (err) {
      schemaCard.innerHTML = `<div class="mono">載入辨識參數失敗: ${escHtml(err)}</div>`;
    }
  }

  function renderHistory(items) {
    if (!items || !items.length) {
      listEl.innerHTML = '<div class="mono">尚無推論紀錄</div>';
      return;
    }
    listEl.innerHTML = items
      .map(
        (it) => `
        <div class="vlm-item">
          ${it.image_b64 ? `<img src="${escHtml(it.image_b64)}" alt="vlm" />` : ""}
          <div>
            <div class="mono">${escHtml(it.model || "?")} · ${escHtml(it.latency_sec)}s · ${escHtml(it.language)} ${it.success ? "" : "[FAIL]"}</div>
            <div>${escHtml(it.response_text || it.error_message || "")}</div>
          </div>
        </div>`
      )
      .join("");
  }

  toggleBtn.addEventListener("click", async () => {
    const nextPaused = !currentPaused;
    toggleBtn.disabled = true;
    try {
      const res = await ctx.api("POST", "/api/settings/apply", {
        node: VLM_NODE,
        values: { paused: nextPaused },
      });
      if (res.ok) {
        updateToggleButton(nextPaused);
        msgEl.textContent = nextPaused
          ? "已暫停辨識"
          : "已啟用辨識（若模型尚未載入，首次推論約需 2–4 分鐘冷載入）";
      } else {
        msgEl.textContent = `切換失敗: ${res.message || res.error || JSON.stringify(res.results)}`;
      }
    } finally {
      toggleBtn.disabled = false;
    }
  });

  container.querySelector("#vlm-reload").addEventListener("click", loadVlmSchema);

  container.querySelector("#vlm-unload").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/vlm/unload", {});
    msgEl.textContent = res.ok ? `已卸載: ${res.message}` : `卸載提示: ${res.message}`;
  });

  loadVlmSchema();
  ctx.api("GET", "/api/vlm/history").then((d) => renderHistory(d.items || []));

  function onTelemetry(frame) {
    if (frame.type === "vlm") renderHistory(frame.items || []);
  }

  return { onTelemetry, getSubscription: () => ({ streams: ["status", "vlm"] }), reload: loadVlmSchema };
}
