// Read-only VLM Sidecar tab: live + 50-item history and model unload.
// Dynamic VLM parameters (paused, interval_sec, language, prompt) live in the Settings tab.

export function initVlmTab(container, ctx) {
  container.innerHTML = `
    <div class="card">
      <div class="row" style="justify-content:space-between;">
        <h3 style="margin:0;">唯讀視覺語言旁路 (r550_vlm)</h3>
        <button id="vlm-unload" class="btn btn-warn" type="button">暫停並卸載模型 (釋放記憶體)</button>
      </div>
      <div class="mono" style="margin-top:8px;color:var(--muted);">
        VLM 參數（paused / interval_sec / language / prompt）請至「參數設定」分頁統一調整。
      </div>
      <div id="vlm-msg" class="mono" style="margin-top:6px;"></div>
    </div>

    <div class="card">
      <h3>最新推論 &amp; 歷史紀錄 (最多 50 筆)</h3>
      <div id="vlm-list"></div>
    </div>
  `;

  const msgEl = container.querySelector("#vlm-msg");
  const listEl = container.querySelector("#vlm-list");

  function escHtml(s) {
    return String(s ?? "")
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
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

  container.querySelector("#vlm-unload").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/vlm/unload", {});
    msgEl.textContent = res.ok ? `已卸載: ${res.message}` : `卸載提示: ${res.message}`;
  });

  ctx.api("GET", "/api/vlm/history").then((d) => renderHistory(d.items || []));

  function onTelemetry(frame) {
    if (frame.type === "vlm") renderHistory(frame.items || []);
  }

  return { onTelemetry, getSubscription: () => ({ streams: ["status", "vlm"] }) };
}
