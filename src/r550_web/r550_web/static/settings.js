// Dynamic Schema-Driven Settings tab.

export function initSettingsTab(container, ctx) {
  container.innerHTML = `
    <div class="card">
      <div class="row" style="justify-content:space-between;">
        <h3 style="margin:0;">動態參數設定 (settings_schema.yaml 自動發現)</h3>
        <button id="settings-reload" class="btn" type="button">重新整理 Schema</button>
      </div>
      <div id="settings-msg" class="mono" style="margin-top:6px;"></div>
    </div>
    <div id="settings-groups"></div>
  `;

  const groupsBox = container.querySelector("#settings-groups");
  const msgEl = container.querySelector("#settings-msg");
  const previewImgs = new Map();
  let activePreviewTopic = "";

  function readGroupValues(card, group) {
    const out = {};
    for (const f of group.fields) {
      const input = card.querySelector(`[data-field="${CSS.escape(f.name)}"]`);
      if (!input) continue;
      if (f.type === "boolean") out[f.name] = Boolean(input.checked);
      else if (f.type === "number" || f.type === "slider") out[f.name] = Number(input.value);
      else out[f.name] = input.value;
    }
    return out;
  }

  function renderField(f) {
    const val = f.value ?? f.default ?? "";
    if (f.type === "boolean") {
      return `<div class="field-row"><label>${f.label}</label><input data-field="${f.name}" type="checkbox" ${val ? "checked" : ""} /></div>`;
    }
    if (f.type === "select") {
      const opts = (f.options || []).map(
        (o) => `<option value="${o}" ${String(val) === String(o) ? "selected" : ""}>${o}</option>`
      ).join("");
      return `<div class="field-row"><label>${f.label}</label><select data-field="${f.name}">${opts}</select></div>`;
    }
    if (f.type === "slider" || f.type === "number") {
      return `
        <div class="field-row">
          <label>${f.label}</label>
          <input data-field="${f.name}" type="number" min="${f.min ?? ""}" max="${f.max ?? ""}" step="${f.step ?? "any"}" value="${val}" style="width:110px;" />
        </div>`;
    }
    return `<div class="field-row"><label>${f.label}</label><input data-field="${f.name}" type="text" value="${val}" /></div>`;
  }

  async function loadSchemas() {
    previewImgs.clear();
    activePreviewTopic = "";
    const data = await ctx.api("GET", "/api/settings/schema");
    groupsBox.innerHTML = "";
    for (const group of data.groups || []) {
      const card = document.createElement("div");
      card.className = "card";
      const previewHtml = group.preview_image_topic
        ? `<img class="cam-preview" data-preview="${group.preview_image_topic}" alt="調參預覽 (${group.preview_image_topic})" style="margin-top:8px;" />`
        : "";
      card.innerHTML = `
        <div class="row" style="justify-content:space-between;">
          <h3 style="margin:0;">${group.title} <span class="mono">(${group.node})</span></h3>
          <span class="chip ${group.node_online ? "good" : ""}">${group.node_online ? "在線" : "離線"}</span>
        </div>
        ${(group.fields || []).map(renderField).join("")}
        <div class="row" style="margin-top:10px;">
          <button class="btn btn-primary" data-act="apply" type="button">套用 (本次執行)</button>
          <button class="btn btn-success" data-act="save" type="button">儲存為預設</button>
          <button class="btn btn-warn" data-act="reset" type="button">還原出廠預設</button>
        </div>
        ${previewHtml}
      `;
      if (group.preview_image_topic) {
        activePreviewTopic = group.preview_image_topic;
        previewImgs.set(group.preview_image_topic, card.querySelector("img[data-preview]"));
      }
      card.querySelector('[data-act="apply"]').addEventListener("click", async () => {
        const res = await ctx.api("POST", "/api/settings/apply", {
          node: group.node,
          values: readGroupValues(card, group),
        });
        msgEl.textContent = res.ok ? `已套用 ${group.node}` : `套用失敗: ${res.message || JSON.stringify(res.results)}`;
      });
      card.querySelector('[data-act="save"]').addEventListener("click", async () => {
        const res = await ctx.api("POST", "/api/settings/save", {
          node: group.node,
          values: readGroupValues(card, group),
        });
        msgEl.textContent = res.ok ? `已儲存預設至 ${res.overrides_path}` : "儲存失敗";
      });
      card.querySelector('[data-act="reset"]').addEventListener("click", async () => {
        await ctx.api("POST", "/api/settings/reset", { node: group.node });
        msgEl.textContent = `已清除 ${group.node} 覆蓋設定`;
        loadSchemas();
      });
      groupsBox.appendChild(card);
    }
    ctx.refreshTelemetrySubscription();
  }

  container.querySelector("#settings-reload").addEventListener("click", loadSchemas);

  function onTelemetry(frame) {
    if (frame.type === "image" && previewImgs.has(frame.topic)) {
      const img = previewImgs.get(frame.topic);
      const mime = frame.format && frame.format.includes("png") ? "image/png" : "image/jpeg";
      img.src = `data:${mime};base64,${frame.data_b64}`;
    }
  }

  function getSubscription() {
    if (!activePreviewTopic) return { streams: ["status"] };
    return {
      streams: ["status", "preview"],
      image_topic: activePreviewTopic,
      image_fps: 5,
    };
  }

  loadSchemas();
  return { onTelemetry, getSubscription, reload: loadSchemas };
}
