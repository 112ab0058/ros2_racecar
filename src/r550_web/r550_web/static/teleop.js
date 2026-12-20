// Teleop tab: single 3x3 8-way D-pad (pointer + keyboard) and stack lifecycle/preflight.

const SECTOR_LABELS = {
  straight: "前進",
  right: "右轉",
  full_right: "右滿舵",
  back_right: "右後退",
  back: "後退",
  back_left: "左後退",
  full_left: "左滿舵",
  left: "左轉",
};

const KEY_TO_ACTION = {
  q: "full_left",
  w: "straight",
  arrowup: "straight",
  e: "full_right",
  a: "left",
  arrowleft: "left",
  s: "back",
  arrowdown: "back",
  d: "right",
  arrowright: "right",
  z: "back_left",
  c: "back_right",
  x: "stop",
  " ": "stop",
};

export function initTeleopTab(container, ctx) {
  const caLinkHtml =
    window.location.protocol === "https:"
      ? '<a class="btn" href="/ca.crt">下載 CA 憑證</a>'
      : "";

  container.innerHTML = `
    <div class="card">
      <div class="row" style="justify-content:space-between; margin-bottom:8px;">
        <h3 style="margin:0;">手動遙控 8-way D-pad (按住才動，放開即停)</h3>
        <div class="row">
          <button id="spd-down" class="btn" type="button">- 速度</button>
          <span id="spd-val" class="mono">0.10 m/s</span>
          <button id="spd-up" class="btn" type="button">+ 速度</button>
        </div>
      </div>
      <div class="drive-grid">
        <button class="drive-btn" data-a="full_left" type="button">左滿舵 (Q)</button>
        <button class="drive-btn" data-a="straight" type="button">前進 (W/↑)</button>
        <button class="drive-btn" data-a="full_right" type="button">右滿舵 (E)</button>
        <button class="drive-btn" data-a="left" type="button">左轉 (A/←)</button>
        <button class="drive-btn" data-a="back" type="button">後退 (S/↓)</button>
        <button class="drive-btn" data-a="right" type="button">右轉 (D/→)</button>
        <button class="drive-btn" data-a="back_left" type="button">左後退 (Z)</button>
        <div class="mono" id="teleop-state" style="display:flex;align-items:center;justify-content:center;">停止</div>
        <button class="drive-btn" data-a="back_right" type="button">右後退 (C)</button>
      </div>
      <div class="mono" style="margin-top:8px;color:var(--muted);">鍵盤操作：Q/W/E/A/S/D/Z/C 或方向鍵按住行駛，Space/X 立即停車。</div>
    </div>

    <div class="card">
      <div class="row" style="justify-content:space-between;">
        <h3 style="margin:0;">車載系統啟停 &amp; 硬體檢查</h3>
        <div class="row">
          ${caLinkHtml}
          <button id="preflight-btn" class="btn" type="button">重新檢查</button>
          <button id="stack-start-btn" class="btn btn-success" type="button">啟動車載系統</button>
          <button id="stack-stop-btn" class="btn btn-danger" type="button">關閉車載系統</button>
        </div>
      </div>
      <div id="stack-msg" class="mono" style="margin-top:8px;"></div>
      <pre id="preflight-box" class="mono" style="white-space:pre-wrap;margin-top:8px;"></pre>
    </div>
  `;

  let speed = 0.10;
  let activeAction = null;
  let holdTimer = null;
  let activePointer = null;
  let heldBtn = null;
  let heldKey = null;

  const spdVal = container.querySelector("#spd-val");
  const teleopState = container.querySelector("#teleop-state");

  function sendTeleop(action) {
    ctx.sendControl({
      type: "teleop",
      action: action || "stop",
      speed,
      ts: performance.now(),
    });
  }

  function setDrive(action) {
    if (action === activeAction) return;
    activeAction = action;
    teleopState.textContent = action ? SECTOR_LABELS[action] || action : "停止";
    if (!action) {
      if (holdTimer) {
        clearInterval(holdTimer);
        holdTimer = null;
      }
      sendTeleop("stop");
      return;
    }
    sendTeleop(action);
    if (!holdTimer) {
      holdTimer = setInterval(() => {
        if (activeAction) {
          sendTeleop(activeAction);
        }
      }, 100);
    }
  }

  function releaseAll() {
    activePointer = null;
    heldKey = null;
    if (heldBtn) {
      heldBtn.classList.remove("held");
      heldBtn = null;
    }
    setDrive(null);
  }

  function capturePointer(e, el) {
    e.preventDefault();
    releaseAll();
    activePointer = e.pointerId;
    try {
      el.setPointerCapture(e.pointerId);
    } catch (_err) {
      // document listeners still enforce release
    }
  }

  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) {
    document.addEventListener(ev, (e) => {
      if (e.pointerId === activePointer) {
        releaseAll();
      }
    });
  }
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseAll();
  });
  window.addEventListener("blur", releaseAll);
  window.addEventListener("pagehide", releaseAll);

  container.querySelector("#spd-down").addEventListener("click", () => {
    speed = Math.max(0.05, Math.round((speed - 0.05) * 100) / 100);
    spdVal.textContent = `${speed.toFixed(2)} m/s`;
  });
  container.querySelector("#spd-up").addEventListener("click", () => {
    speed = Math.min(0.15, Math.round((speed + 0.05) * 100) / 100);
    spdVal.textContent = `${speed.toFixed(2)} m/s`;
  });

  for (const btn of container.querySelectorAll(".drive-btn")) {
    btn.addEventListener("pointerdown", (e) => {
      capturePointer(e, btn);
      heldBtn = btn;
      btn.classList.add("held");
      setDrive(btn.dataset.a);
    });
    btn.addEventListener("contextmenu", (e) => e.preventDefault());
  }

  document.addEventListener("keydown", (e) => {
    if (!container.classList.contains("active")) return;
    const tag = document.activeElement?.tagName;
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
    const key = e.key.toLowerCase();
    const action = KEY_TO_ACTION[key];
    if (!action) return;
    e.preventDefault();
    if (e.repeat) return;
    if (action === "stop") {
      releaseAll();
      return;
    }
    heldKey = key;
    if (heldBtn) heldBtn.classList.remove("held");
    heldBtn = container.querySelector(`.drive-btn[data-a="${action}"]`);
    if (heldBtn) heldBtn.classList.add("held");
    setDrive(action);
  });

  document.addEventListener("keyup", (e) => {
    if (heldKey && e.key.toLowerCase() === heldKey) {
      releaseAll();
    }
  });

  const preflightBox = container.querySelector("#preflight-box");
  const stackMsg = container.querySelector("#stack-msg");

  async function refreshPreflight() {
    const data = await ctx.api("GET", "/api/preflight");
    const b = data.build_info || {};
    const devLines = (data.devices?.items || []).map(
      (d) => `  ${d.path}: exists=${d.exists}, occupied=${(d.occupied_by || []).length}`
    );
    preflightBox.textContent = [
      `Linger: ${data.linger?.status} (ok=${data.linger?.ok})`,
      `Wi-Fi power_save: ${data.wifi_power_save?.status} (ok=${data.wifi_power_save?.ok})`,
      `Build Info: ${b.available ? `${b.branch}@${(b.commit || "").slice(0, 7)} dirty=${b.dirty}` : "未建置"}`,
      "Devices:",
      ...devLines,
    ].join("\n");
  }

  container.querySelector("#preflight-btn").addEventListener("click", refreshPreflight);
  container.querySelector("#stack-start-btn").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/stack/start", {});
    stackMsg.textContent = res.ok ? `已啟動 PID=${res.pid}` : `啟動拒絕: ${res.message || res.error}`;
    refreshPreflight();
    if (ctx.onStackChanged) ctx.onStackChanged();
  });
  container.querySelector("#stack-stop-btn").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/stack/stop", {});
    stackMsg.textContent = res.stopped ? "已關閉車載系統並釋放硬體" : "車載系統未啟動";
    refreshPreflight();
    if (ctx.onStackChanged) ctx.onStackChanged();
  });

  refreshPreflight();
  return { releaseAll, refreshPreflight };
}
