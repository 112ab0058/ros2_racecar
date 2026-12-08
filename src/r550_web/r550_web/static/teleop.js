// Teleop tab: button pad, 8-way Ackermann joystick, phone tilt control, and stack lifecycle/preflight.

const SECTOR_ACTIONS = [
  "full_right",
  "right",
  "straight",
  "left",
  "full_left",
  "back_left",
  "back",
  "back_right",
];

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

export function initTeleopTab(container, ctx) {
  container.innerHTML = `
    <div class="card">
      <div class="row" style="justify-content:space-between; margin-bottom:8px;">
        <h3 style="margin:0;">手動遙控 (按住才動，放開即停)</h3>
        <div class="row">
          <button id="spd-down" class="btn" type="button">- 速度</button>
          <span id="spd-val" class="mono">0.10 m/s</span>
          <button id="spd-up" class="btn" type="button">+ 速度</button>
        </div>
      </div>
      <div class="drive-grid">
        <button class="drive-btn" data-a="full_left" type="button">左滿舵</button>
        <button class="drive-btn" data-a="straight" type="button">前進</button>
        <button class="drive-btn" data-a="full_right" type="button">右滿舵</button>
        <button class="drive-btn" data-a="left" type="button">左轉</button>
        <button class="drive-btn" data-a="back" type="button">後退</button>
        <button class="drive-btn" data-a="right" type="button">右轉</button>
        <button class="drive-btn" data-a="back_left" type="button">左後退</button>
        <div class="mono" id="teleop-state" style="display:flex;align-items:center;justify-content:center;">停止</div>
        <button class="drive-btn" data-a="back_right" type="button">右後退</button>
      </div>
      <div class="joy-wrap">
        <div>
          <div class="dial" id="joy-pad"><div class="knob" id="joy-knob"></div></div>
          <div class="mono" style="text-align:center;margin-top:4px;">八向阿克曼搖桿</div>
        </div>
        <div>
          <div class="dial" id="tilt-dial"><div class="knob" id="tilt-ball"></div></div>
          <div class="row" style="justify-content:center;margin-top:6px;">
            <button id="tilt-enable" class="btn btn-primary" type="button">啟用重力感測</button>
            <button id="tilt-hold" class="btn btn-success" type="button" hidden>按住傾斜行駛</button>
          </div>
          <div id="tilt-hint" class="mono" style="text-align:center;margin-top:4px;"></div>
        </div>
      </div>
    </div>

    <div class="card">
      <div class="row" style="justify-content:space-between;">
        <h3 style="margin:0;">ROS 堆疊生命週期 &amp; 硬體預檢</h3>
        <div class="row">
          <a class="btn" href="/ca.crt">下載 CA 憑證</a>
          <button id="preflight-btn" class="btn" type="button">重新預檢</button>
          <button id="stack-start-btn" class="btn btn-success" type="button">啟動 ROS 堆疊</button>
          <button id="stack-stop-btn" class="btn btn-danger" type="button">關閉全部節點</button>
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
  let tiltHeld = false;
  let sensorEnabled = false;
  let neutral = null;
  let lastTilt = null;

  const spdVal = container.querySelector("#spd-val");
  const teleopState = container.querySelector("#teleop-state");
  const joyPad = container.querySelector("#joy-pad");
  const joyKnob = container.querySelector("#joy-knob");
  const tiltDial = container.querySelector("#tilt-dial");
  const tiltBall = container.querySelector("#tilt-ball");
  const tiltEnableBtn = container.querySelector("#tilt-enable");
  const tiltHoldBtn = container.querySelector("#tilt-hold");
  const tiltHint = container.querySelector("#tilt-hint");

  for (const dial of [joyPad, tiltDial]) {
    SECTOR_ACTIONS.forEach((act, idx) => {
      const span = document.createElement("span");
      const ang = (idx * Math.PI) / 4;
      span.className = "lbl";
      span.dataset.a = act;
      span.textContent = SECTOR_LABELS[act];
      span.style.left = `${50 + 40 * Math.cos(ang)}%`;
      span.style.top = `${50 - 40 * Math.sin(ang)}%`;
      dial.appendChild(span);
    });
  }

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
    tiltHeld = false;
    if (heldBtn) {
      heldBtn.classList.remove("held");
      heldBtn = null;
    }
    for (const k of [joyKnob, tiltBall]) {
      k.style.transform = "";
      k.classList.remove("on");
    }
    for (const l of container.querySelectorAll(".lbl.on")) {
      l.classList.remove("on");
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

  function steerDial(dialEl, knobEl, x, y) {
    const d = Math.hypot(x, y);
    if (d > 1) {
      x /= d;
      y /= d;
    }
    const radius = dialEl.clientWidth / 2;
    knobEl.style.transform = `translate(${x * 0.72 * radius}px, ${-y * 0.72 * radius}px)`;
    const idx = (Math.round(Math.atan2(y, x) / (Math.PI / 4)) + 8) % 8;
    const act = d < 0.3 ? null : SECTOR_ACTIONS[idx];
    knobEl.classList.toggle("on", !!act);
    for (const l of dialEl.querySelectorAll(".lbl")) {
      l.classList.toggle("on", l.dataset.a === act);
    }
    setDrive(act);
  }

  function handleStick(e) {
    const r = joyPad.getBoundingClientRect();
    const scale = (0.72 * r.width) / 2;
    steerDial(
      joyPad,
      joyKnob,
      (e.clientX - r.left - r.width / 2) / scale,
      (r.top + r.height / 2 - e.clientY) / scale
    );
  }

  joyPad.addEventListener("pointerdown", (e) => {
    capturePointer(e, joyPad);
    handleStick(e);
  });
  joyPad.addEventListener("pointermove", (e) => {
    if (e.pointerId === activePointer) handleStick(e);
  });

  if (!window.isSecureContext) {
    tiltEnableBtn.disabled = true;
    tiltHint.textContent = "重力控制需要 HTTPS";
  }

  tiltEnableBtn.addEventListener("click", async () => {
    try {
      if (
        typeof DeviceOrientationEvent !== "undefined" &&
        typeof DeviceOrientationEvent.requestPermission === "function"
      ) {
        const res = await DeviceOrientationEvent.requestPermission();
        if (res !== "granted") throw new Error("permission denied");
      }
      window.addEventListener("deviceorientation", (e) => {
        if (e.beta === null || e.gamma === null) return;
        lastTilt = [e.beta, e.gamma];
        if (tiltHeld && neutral) {
          steerDial(
            tiltDial,
            tiltBall,
            (e.gamma - neutral[1]) / 20,
            -(e.beta - neutral[0]) / 20
          );
        }
      });
      sensorEnabled = true;
      tiltEnableBtn.hidden = true;
      tiltHoldBtn.hidden = false;
      tiltHint.textContent = "按住「按住傾斜行駛」後傾斜手機";
    } catch (err) {
      tiltHint.textContent = `感測器未授權: ${err.message}`;
    }
  });

  tiltHoldBtn.addEventListener("pointerdown", (e) => {
    if (!sensorEnabled) return;
    capturePointer(e, tiltHoldBtn);
    tiltHeld = true;
    neutral = lastTilt ? [...lastTilt] : [0, 0];
    setDrive("straight");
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
  });
  container.querySelector("#stack-stop-btn").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/stack/stop", {});
    stackMsg.textContent = res.stopped ? "已關閉全部節點並釋放硬體" : "堆疊未運行";
    refreshPreflight();
  });

  refreshPreflight();
  return { releaseAll, refreshPreflight };
}
