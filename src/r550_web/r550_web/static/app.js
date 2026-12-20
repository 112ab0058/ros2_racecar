// Entrypoint module for R550 Control Console.

import { installAudioUnlock, notifyStopReason } from "/static/audio.js";
import { initMissionTab } from "/static/mission.js";
import { initSettingsTab } from "/static/settings.js";
import { initTeleopTab } from "/static/teleop.js";
import { initVlmTab } from "/static/vlm.js";

const TOKEN = new URLSearchParams(window.location.search).get("k") || "";

async function api(method, path, body = undefined) {
  const opts = {
    method,
    cache: "no-store",
    headers: { "X-Console-Token": TOKEN },
  };
  if (body !== undefined) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const resp = await fetch(path, opts);
  return resp.json();
}

let controlWs = null;
let telemetryWs = null;
let activeTab = "teleop";
let rttMs = null;
let latestControlMode = "IDLE";
let latestStrictHold = true;
let latestCommandsEnabled = false;
let lastStackRunning = null;

function sendControl(payload) {
  if (controlWs && controlWs.readyState === WebSocket.OPEN) {
    controlWs.send(JSON.stringify(payload));
  }
}

const tabs = {};

function reloadSchemas() {
  if (tabs.settings && tabs.settings.reload) tabs.settings.reload();
  if (tabs.vlm && tabs.vlm.reload) tabs.vlm.reload();
}

const ctx = {
  api,
  sendControl,
  refreshTelemetrySubscription,
  onStackChanged: reloadSchemas,
};

function updateTopbar(status) {
  const safety = status.safety || {};
  const mission = status.mission || {};
  const control = status.control || {};
  const batt = status.battery || {};
  const odom = status.odom || {};
  const stack = status.stack || {};

  const mode = safety.mode || control.mode || "IDLE";
  const hasSafety = Object.keys(safety).length > 0;
  const commandsEnabled = Boolean(safety.commands_enabled);
  const blockReason = safety.block_reason || "";
  latestControlMode = mode;
  latestStrictHold = Boolean(control.strict_hold);
  latestCommandsEnabled = commandsEnabled;

  const motorBtn = document.getElementById("motor-toggle-btn");
  if (motorBtn) {
    motorBtn.className = `btn motor-toggle ${commandsEnabled ? "motor-enabled" : "motor-locked"}`;
    motorBtn.setAttribute("aria-pressed", commandsEnabled ? "true" : "false");
    motorBtn.textContent = commandsEnabled ? "馬達輸出: 啟用" : "馬達輸出: 鎖定";
  }

  const banner = document.getElementById("mode-banner");
  const bannerModeEl = document.getElementById("banner-mode");
  const bannerSubEl = document.getElementById("banner-sub");
  const subParts = [];
  if (mission.inner_state && mission.inner_state !== "NONE") subParts.push(mission.inner_state);
  if (mission.target_laps !== undefined && mode === "AUTONOMOUS") {
    subParts.push(`${mission.completed_laps || 0}/${mission.target_laps} 圈`);
  }

  if (mode === "ESTOP" || safety.estop_latched) {
    banner.className = "mode-banner mode-estop";
    bannerModeEl.textContent = "ESTOP";
    bannerSubEl.textContent = "急停鎖定";
  } else if (!commandsEnabled && (blockReason === "COMMANDS_DISABLED" || hasSafety)) {
    banner.className = "mode-banner mode-commands-disabled";
    bannerModeEl.textContent = "COMMANDS_DISABLED";
    bannerSubEl.textContent = "馬達輸出鎖定";
  } else if (mode === "IDLE" && (blockReason === "IDLE_DISARMED" || commandsEnabled)) {
    banner.className = "mode-banner mode-idle-disarmed";
    bannerModeEl.textContent = "IDLE_DISARMED";
    bannerSubEl.textContent = subParts.join(" · ") || "待命未授權";
  } else {
    banner.className = `mode-banner mode-${mode.toLowerCase()}`;
    bannerModeEl.textContent = mode;
    bannerSubEl.textContent = subParts.join(" · ") || (hasSafety ? "待命" : "待命 (離線)");
  }

  const reason = mission.stop_reason || (blockReason && blockReason !== "NONE" ? blockReason : "") || control.estop_reason || "";
  document.getElementById("banner-reason").textContent = reason;
  document.getElementById("reset-estop-btn").hidden = mode !== "ESTOP" && !safety.estop_latched;

  notifyStopReason(reason || (mode === "ESTOP" ? "ESTOP" : ""), mode);

  const chipBatt = document.getElementById("chip-batt");
  if (batt.voltage > 0) {
    chipBatt.className = `chip ${batt.low_alert ? "bad" : "good"}`;
    chipBatt.innerHTML = `電池 <b>${batt.voltage.toFixed(2)}V (${Math.round(batt.percent)}%)</b>`;
  }

  const vx = safety.cmd_vx ?? odom.vx ?? 0;
  const wz = safety.cmd_wz ?? odom.wz ?? 0;
  document.getElementById("chip-vel").innerHTML = `速度 <b>${Number(vx).toFixed(2)} / ${Number(wz).toFixed(2)}</b>`;
  const chipStack = document.getElementById("chip-stack");
  const stackRunning = Boolean(stack.running);
  chipStack.className = `chip ${stackRunning ? "good" : ""}`;
  chipStack.innerHTML = `車載系統 <b>${stackRunning ? "運行中" : "未啟動"}</b>`;
  if (lastStackRunning !== null && lastStackRunning !== stackRunning) {
    reloadSchemas();
  }
  lastStackRunning = stackRunning;
}

function updateRtt(ms) {
  rttMs = rttMs === null ? ms : 0.7 * rttMs + 0.3 * ms;
  const chip = document.getElementById("chip-rtt");
  chip.className = `chip ${rttMs < 150 ? "good" : rttMs < 300 ? "warn" : "bad"}`;
  chip.innerHTML = `延遲 <b>${Math.round(rttMs)} ms</b>`;
}

function wsOrigin() {
  const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${window.location.host}`;
}

function connectControlWs() {
  controlWs = new WebSocket(`${wsOrigin()}/ws/control?k=${encodeURIComponent(TOKEN)}`);
  controlWs.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.type === "pong" && typeof msg.ts === "number") {
      updateRtt(Math.max(0, performance.now() - msg.ts));
    }
  };
  controlWs.onclose = () => {
    const chip = document.getElementById("chip-rtt");
    chip.className = "chip bad";
    chip.innerHTML = "延遲 <b>斷線</b>";
    setTimeout(connectControlWs, 500);
  };
}

setInterval(() => {
  if (controlWs && controlWs.readyState === WebSocket.OPEN) {
    if (latestControlMode === "AUTONOMOUS" && !latestStrictHold) {
      sendControl({ type: "heartbeat", ts: performance.now() });
    } else {
      sendControl({ type: "ping", ts: performance.now() });
    }
  }
}, 100);

function refreshTelemetrySubscription() {
  if (!telemetryWs || telemetryWs.readyState !== WebSocket.OPEN) return;
  const tab = tabs[activeTab];
  const sub = tab && tab.getSubscription ? tab.getSubscription() : { streams: ["status"] };
  telemetryWs.send(JSON.stringify({ type: "subscribe", ...sub }));
}

function connectTelemetryWs() {
  telemetryWs = new WebSocket(`${wsOrigin()}/ws/telemetry?k=${encodeURIComponent(TOKEN)}`);
  telemetryWs.onopen = () => refreshTelemetrySubscription();
  telemetryWs.onmessage = (ev) => {
    const frame = JSON.parse(ev.data);
    if (frame.type === "status") {
      updateTopbar(frame);
    } else if (tabs[activeTab] && tabs[activeTab].onTelemetry) {
      tabs[activeTab].onTelemetry(frame);
    }
  };
  telemetryWs.onclose = () => setTimeout(connectTelemetryWs, 800);
}

installAudioUnlock();

tabs.teleop = initTeleopTab(document.getElementById("tab-teleop"), ctx);
tabs.mission = initMissionTab(document.getElementById("tab-mission"), ctx);
tabs.settings = initSettingsTab(document.getElementById("tab-settings"), ctx);
tabs.vlm = initVlmTab(document.getElementById("tab-vlm"), ctx);

for (const btn of document.querySelectorAll(".tab-btn")) {
  btn.addEventListener("click", () => {
    activeTab = btn.dataset.tab;
    for (const b of document.querySelectorAll(".tab-btn")) {
      b.classList.toggle("active", b === btn);
    }
    for (const p of document.querySelectorAll(".tab-panel")) {
      p.classList.toggle("active", p.id === `tab-${activeTab}`);
    }
    if (activeTab !== "teleop" && tabs.teleop.releaseAll) {
      tabs.teleop.releaseAll();
    }
    if (tabs[activeTab] && tabs[activeTab].reload) {
      tabs[activeTab].reload();
    }
    refreshTelemetrySubscription();
  });
}

document.getElementById("estop-btn").addEventListener("click", async () => {
  sendControl({ type: "estop", ts: performance.now() });
  await api("POST", "/api/estop", {});
});

document.getElementById("motor-toggle-btn").addEventListener("click", async (ev) => {
  const btn = ev.currentTarget;
  btn.disabled = true;
  try {
    const res = await api("POST", "/api/safety/commands", { enabled: !latestCommandsEnabled });
    if (!res.ok) {
      document.getElementById("banner-reason").textContent = res.message || res.error || "切換馬達輸出失敗";
    }
  } finally {
    btn.disabled = false;
  }
});

document.getElementById("reset-estop-btn").addEventListener("click", async () => {
  await api("POST", "/api/reset_estop", { reason: "topbar_reset" });
});

connectControlWs();
connectTelemetryWs();
