// Shared declarative settings_schema.yaml form renderer and action binder.

export function escHtml(s) {
  return String(s ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

export function renderField(f) {
  const val = f.value ?? f.default ?? "";
  const name = escHtml(f.name);
  const label = escHtml(f.label);
  if (f.type === "boolean") {
    return `<div class="field-row"><label>${label}</label><input data-field="${name}" type="checkbox" ${val ? "checked" : ""} /></div>`;
  }
  if (f.type === "select") {
    const opts = (f.options || [])
      .map((o) => `<option value="${escHtml(o)}" ${String(val) === String(o) ? "selected" : ""}>${escHtml(o)}</option>`)
      .join("");
    return `<div class="field-row"><label>${label}</label><select data-field="${name}">${opts}</select></div>`;
  }
  if (f.type === "slider" || f.type === "number") {
    return `
      <div class="field-row">
        <label>${label}</label>
        <input data-field="${name}" type="number" min="${escHtml(f.min ?? "")}" max="${escHtml(f.max ?? "")}" step="${escHtml(f.step ?? "any")}" value="${escHtml(val)}" style="width:110px;" />
      </div>`;
  }
  return `<div class="field-row"><label>${label}</label><input data-field="${name}" type="text" value="${escHtml(val)}" /></div>`;
}

export function readGroupValues(card, group) {
  const out = {};
  for (const f of group.fields || []) {
    const input = card.querySelector(`[data-field="${CSS.escape(f.name)}"]`);
    if (!input) continue;
    if (f.type === "boolean") out[f.name] = Boolean(input.checked);
    else if (f.type === "number" || f.type === "slider") out[f.name] = Number(input.value);
    else out[f.name] = input.value;
  }
  return out;
}

export function bindSchemaActions(card, group, ctx, msgEl, { onApply, onReload } = {}) {
  card.querySelector('[data-act="apply"]').addEventListener("click", async () => {
    const values = readGroupValues(card, group);
    const res = await ctx.api("POST", "/api/settings/apply", {
      node: group.node,
      values,
    });
    if (onApply) onApply(res, values);
    msgEl.textContent = res.ok
      ? `已套用 ${group.node}`
      : `套用失敗: ${res.message || JSON.stringify(res.results)}`;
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
    if (onReload) onReload();
  });
}
