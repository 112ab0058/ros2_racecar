// Read-only Telemetry Monitor (:9444) client.
// Never sends control commands or console_token; strictly read-only observation.

// Ref: docs/REFERENCE.md#HW-GEOM (rear-axle-origin 0.271 m x 0.190 m chassis footprint)
const FOOTPRINT = [
  [-0.031, -0.095],
  [0.24, -0.095],
  [0.24, 0.095],
  [-0.031, 0.095],
];

const DEFAULT_LOG_LINES = 120;

let latestMap = null;
let monitorWs = null;

function setBar(el, pct) {
  if (!el) return;
  const val = Number.isFinite(pct) ? Math.max(0, Math.min(100, pct)) : 0;
  el.style.width = `${val.toFixed(1)}%`;
  el.className = `mon-bar-fill ${val >= 90 ? "bad" : val >= 75 ? "warn" : ""}`;
}

function updateStatus(payload) {
  const status = payload.status || payload || {};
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

  const banner = document.getElementById("mon-mode-banner");
  const modeEl = document.getElementById("mon-mode");
  const subEl = document.getElementById("mon-mode-sub");
  const reasonEl = document.getElementById("mon-mode-reason");

  if (mode === "ESTOP" || safety.estop_latched) {
    banner.className = "mode-banner mode-estop";
    modeEl.textContent = "ESTOP";
    subEl.textContent = "急停鎖定";
  } else if (!commandsEnabled && (blockReason === "COMMANDS_DISABLED" || hasSafety)) {
    banner.className = "mode-banner mode-commands-disabled";
    modeEl.textContent = "COMMANDS_DISABLED";
    subEl.textContent = "馬達輸出鎖定";
  } else {
    banner.className = `mode-banner mode-${String(mode).toLowerCase()}`;
    modeEl.textContent = mode;
    subEl.textContent = mission.inner_state && mission.inner_state !== "NONE" ? mission.inner_state : "唯讀監看";
  }
  reasonEl.textContent =
    mission.stop_reason ||
    (blockReason && blockReason !== "NONE" ? blockReason : "") ||
    control.estop_reason ||
    "";

  const chipBatt = document.getElementById("mon-chip-batt");
  if (batt.voltage > 0) {
    chipBatt.className = `chip ${batt.low_alert ? "bad" : "good"}`;
    chipBatt.innerHTML = `電池 <b>${Number(batt.voltage).toFixed(2)}V (${Math.round(batt.percent || 0)}%)</b>`;
  }

  const vx = safety.cmd_vx ?? odom.vx ?? 0;
  const wz = safety.cmd_wz ?? odom.wz ?? 0;
  document.getElementById("mon-chip-vel").innerHTML = `速度 <b>${Number(vx).toFixed(2)} / ${Number(wz).toFixed(2)}</b>`;

  const chipStack = document.getElementById("mon-chip-stack");
  chipStack.className = `chip ${stack.running ? "good" : ""}`;
  chipStack.innerHTML = `車載系統 <b>${stack.running ? "運行中" : "停止"}</b>`;

  document.getElementById("mon-safety").textContent = hasSafety ? mode : "離線";
  document.getElementById("mon-motor").textContent = commandsEnabled ? "啟用" : "鎖定";
  document.getElementById("mon-block").textContent = blockReason || "NONE";
  document.getElementById("mon-mission").textContent = mission.mode ? `${mission.mode} (${mission.inner_state || "NONE"})` : "--";
  document.getElementById("mon-laps").textContent =
    mission.target_laps !== undefined ? `${mission.completed_laps || 0} / ${mission.target_laps}` : "--";
  document.getElementById("mon-odom").textContent =
    odom.x !== undefined ? `x=${Number(odom.x).toFixed(2)} y=${Number(odom.y).toFixed(2)} yaw=${Number(odom.yaw || 0).toFixed(2)}` : "--";

  if (payload.host) {
    updateHost(payload.host);
  }
  if (payload.ros_health) {
    updateRosHealth(payload.ros_health);
  }
}

function updateHost(host) {
  const cpuPct = host.cpu_pct;
  document.getElementById("mon-cpu").textContent = cpuPct !== null && cpuPct !== undefined ? `${Number(cpuPct).toFixed(1)} %` : "-- %";
  setBar(document.getElementById("mon-cpu-bar"), cpuPct ?? 0);

  const mem = host.memory || {};
  document.getElementById("mon-mem").textContent = `${mem.used_mb ?? 0} / ${mem.total_mb ?? 0} MiB (${mem.used_pct ?? 0}%)`;
  setBar(document.getElementById("mon-mem-bar"), mem.used_pct ?? 0);

  document.getElementById("mon-swap").textContent = `${mem.swap_used_mb ?? 0} / ${mem.swap_total_mb ?? 0} MiB (${mem.swap_pct ?? 0}%)`;
  setBar(document.getElementById("mon-swap-bar"), mem.swap_pct ?? 0);

  const thermals = Array.isArray(host.thermals) ? host.thermals : [];
  document.getElementById("mon-thermals").textContent =
    thermals.length > 0 ? thermals.map((t) => `${t.type}: ${t.temp_c}°C`).join(" · ") : "無感測資料";

  const ollama = host.ollama || {};
  if (!ollama.reachable) {
    document.getElementById("mon-ollama").textContent = `離線 (${ollama.error || "unreachable"})`;
  } else if (!ollama.models || ollama.models.length === 0) {
    document.getElementById("mon-ollama").textContent = "在線 · 無駐留模型";
  } else {
    document.getElementById("mon-ollama").textContent = ollama.models
      .map((m) => `${m.name} (${m.vram_mb || m.size_mb} MiB)`)
      .join(", ");
  }
}

function updateRosHealth(health) {
  const overall = health.status || "UNKNOWN";
  const chipRos = document.getElementById("mon-chip-ros");
  chipRos.className = `chip ${overall === "OK" ? "good" : overall === "WARN" ? "warn" : overall === "ERROR" ? "bad" : ""}`;
  chipRos.innerHTML = `ROS 健康 <b>${overall}</b>`;

  const nodes = Array.isArray(health.nodes) ? health.nodes : [];
  document.getElementById("mon-node-count").textContent = String(health.node_count ?? nodes.length);
  const nodeList = document.getElementById("mon-node-list");
  nodeList.replaceChildren();
  for (const nodeName of nodes) {
    const li = document.createElement("li");
    li.className = "chip";
    li.textContent = nodeName;
    nodeList.appendChild(li);
  }

  const diags = Array.isArray(health.diagnostics) ? health.diagnostics : [];
  const tbody = document.getElementById("mon-diag-body");
  tbody.replaceChildren();
  if (diags.length === 0) {
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 4;
    td.className = "banner-sub";
    td.textContent = "尚無 /diagnostics 資料";
    tr.appendChild(td);
    tbody.appendChild(tr);
    return;
  }

  for (const d of diags) {
    const tr = document.createElement("tr");
    const tdName = document.createElement("td");
    tdName.textContent = d.name || "";
    const tdLvl = document.createElement("td");
    tdLvl.className = `lvl-${d.level || "STALE"}`;
    tdLvl.textContent = d.level || "STALE";
    const tdMsg = document.createElement("td");
    tdMsg.textContent = d.message || "";
    const tdAge = document.createElement("td");
    tdAge.textContent = String(d.age_sec ?? "--");
    tr.append(tdName, tdLvl, tdMsg, tdAge);
    tbody.appendChild(tr);
  }
}

function updateVlm(items) {
  const box = document.getElementById("mon-vlm-list");
  if (!Array.isArray(items) || items.length === 0) {
    box.textContent = "尚無觀察紀錄";
    return;
  }
  box.replaceChildren();
  for (const item of items.slice(0, 5)) {
    const card = document.createElement("div");
    card.style.padding = "6px 0";
    card.style.borderBottom = "1px solid var(--border)";
    const title = document.createElement("div");
    title.style.fontWeight = "600";
    title.textContent = `[${item.model || "VLM"}] ${item.success ? "OK" : "ERR"} (${item.latency_sec ?? 0}s)`;
    const body = document.createElement("div");
    body.textContent = item.response_text || item.error_message || "";
    card.append(title, body);
    box.appendChild(card);
  }
}

function renderMap(nav) {
  const canvas = document.getElementById("mon-map-canvas");
  if (!canvas) return;
  const g = canvas.getContext("2d");
  if (nav.map) latestMap = nav.map;

  g.fillStyle = "#0b0f14";
  g.fillRect(0, 0, canvas.width, canvas.height);

  if (!latestMap) {
    g.fillStyle = "#8b9bb0";
    g.font = "14px sans-serif";
    g.fillText("等待 /map 佔據網格...", 20, 32);
    return;
  }

  const raw = atob(latestMap.cells_b64);
  const w = latestMap.width;
  const h = latestMap.height;
  const scale = Math.min(canvas.width / w, canvas.height / h);
  const offX = (canvas.width - w * scale) / 2;
  const offY = (canvas.height - h * scale) / 2;

  const offCanvas = document.createElement("canvas");
  offCanvas.width = w;
  offCanvas.height = h;
  const og = offCanvas.getContext("2d");
  const img = og.createImageData(w, h);
  for (let row = 0; row < h; row++) {
    for (let col = 0; col < w; col++) {
      const v = raw.charCodeAt(row * w + col);
      const dstRow = h - 1 - row;
      const idx = (dstRow * w + col) * 4;
      const c = v === 255 ? 235 : v === 0 ? 32 : 70;
      img.data[idx] = c;
      img.data[idx + 1] = c;
      img.data[idx + 2] = c + 8;
      img.data[idx + 3] = 255;
    }
  }
  og.putImageData(img, 0, 0);
  g.imageSmoothingEnabled = false;
  g.drawImage(offCanvas, offX, offY, w * scale, h * scale);

  const worldToCanvas = (wx, wy) => [
    offX + ((wx - latestMap.origin_x) / latestMap.resolution) * scale,
    offY + (h - (wy - latestMap.origin_y) / latestMap.resolution) * scale,
  ];

  if (Array.isArray(nav.path) && nav.path.length > 1) {
    g.strokeStyle = "#2f81f7";
    g.lineWidth = 2;
    g.beginPath();
    nav.path.forEach(([px, py], i) => {
      const [cx, cy] = worldToCanvas(px, py);
      if (i === 0) g.moveTo(cx, cy);
      else g.lineTo(cx, cy);
    });
    g.stroke();
  }

  if (nav.rolling_goal) {
    const [gx, gy] = worldToCanvas(nav.rolling_goal.x, nav.rolling_goal.y);
    g.fillStyle = "#d29922";
    g.beginPath();
    g.arc(gx, gy, 5, 0, Math.PI * 2);
    g.fill();
  }

  if (nav.pose) {
    const { x, y, yaw } = nav.pose;
    if (nav.scan && Array.isArray(nav.scan.points)) {
      g.fillStyle = "#f85149";
      for (const [lx, ly] of nav.scan.points) {
        const wx = x + lx * Math.cos(yaw) - ly * Math.sin(yaw);
        const wy = y + lx * Math.sin(yaw) + ly * Math.cos(yaw);
        const [cx, cy] = worldToCanvas(wx, wy);
        g.fillRect(cx - 1, cy - 1, 2, 2);
      }
    }
    g.strokeStyle = "#2ea043";
    g.lineWidth = 2;
    g.beginPath();
    FOOTPRINT.forEach(([fx, fy], i) => {
      const wx = x + fx * Math.cos(yaw) - fy * Math.sin(yaw);
      const wy = y + fx * Math.sin(yaw) + fy * Math.cos(yaw);
      const [cx, cy] = worldToCanvas(wx, wy);
      if (i === 0) g.moveTo(cx, cy);
      else g.lineTo(cx, cy);
    });
    g.closePath();
    g.stroke();
  }
}

function updateImage(frame) {
  const img = document.getElementById("mon-cam-img");
  const statusEl = document.getElementById("mon-cam-status");
  if (!img || !frame || !frame.data_b64) return;
  const rawFmt = String(frame.format || "jpeg").toLowerCase();
  const mimeSub = rawFmt.includes("png") ? "png" : "jpeg";
  img.src = `data:image/${mimeSub};base64,${frame.data_b64}`;
  img.hidden = false;
  if (statusEl) {
    statusEl.textContent = `${frame.topic || ""} · seq #${frame.seq ?? 0}`;
  }
}

function updateLogs(payload) {
  const view = document.getElementById("mon-log-view");
  const meta = document.getElementById("mon-log-meta");
  const autoscroll = document.getElementById("mon-log-autoscroll");
  if (!view) return;
  if (!payload || !payload.exists) {
    view.textContent = "尚無 stack.log 紀錄檔";
    if (meta) meta.textContent = "";
    return;
  }
  const text = payload.text || "";
  view.textContent = text || "(stack.log 目前為空)";
  if (meta) {
    const kb = (Number(payload.size_bytes || 0) / 1024).toFixed(1);
    const lineCount = Array.isArray(payload.lines) ? payload.lines.length : 0;
    meta.textContent = `${lineCount} 行 · ${kb} KiB`;
  }
  if (autoscroll && autoscroll.checked) {
    view.scrollTop = view.scrollHeight;
  }
}

function sendSubscribe() {
  if (!monitorWs || monitorWs.readyState !== WebSocket.OPEN) return;
  const camEnable = document.getElementById("mon-cam-enable");
  const camTopic = document.getElementById("mon-cam-topic");
  const camFps = document.getElementById("mon-cam-fps");
  const camImg = document.getElementById("mon-cam-img");
  const camStatus = document.getElementById("mon-cam-status");

  const streams = ["status", "map", "scan", "path", "vlm", "logs"];
  const wantCam = Boolean(camEnable && camEnable.checked);
  if (wantCam) {
    streams.push("camera");
    if (camStatus && camImg && camImg.hidden) {
      camStatus.textContent = `等待 ${camTopic ? camTopic.value : ""} 畫面...`;
    }
  } else {
    if (camImg) {
      camImg.hidden = true;
      camImg.removeAttribute("src");
    }
    if (camStatus) {
      camStatus.textContent = "未啟用相機串流（唯讀按需訂閱）";
    }
  }

  monitorWs.send(
    JSON.stringify({
      type: "subscribe",
      streams,
      image_topic: camTopic ? camTopic.value : "/camera/image/compressed",
      image_fps: camFps ? Number(camFps.value) : 2,
      log_lines: DEFAULT_LOG_LINES,
    }),
  );
}

async function refreshLogs() {
  try {
    const resp = await fetch(`/api/monitor/logs?lines=${DEFAULT_LOG_LINES}`, { cache: "no-store" });
    if (resp.ok) {
      updateLogs(await resp.json());
    }
  } catch (_err) {
    // WebSocket loop will retry automatically.
  }
}

function wireControls() {
  for (const id of ["mon-cam-enable", "mon-cam-topic", "mon-cam-fps"]) {
    const el = document.getElementById(id);
    if (el) el.addEventListener("change", sendSubscribe);
  }
  const refreshBtn = document.getElementById("mon-log-refresh");
  if (refreshBtn) {
    refreshBtn.addEventListener("click", refreshLogs);
  }
}

async function bootstrap() {
  try {
    const [snapResp, mapResp, logResp] = await Promise.all([
      fetch("/api/monitor/snapshot", { cache: "no-store" }),
      fetch("/api/monitor/map", { cache: "no-store" }),
      fetch(`/api/monitor/logs?lines=${DEFAULT_LOG_LINES}`, { cache: "no-store" }),
    ]);
    if (snapResp.ok) {
      updateStatus(await snapResp.json());
    }
    if (mapResp.ok) {
      renderMap(await mapResp.json());
    }
    if (logResp.ok) {
      updateLogs(await logResp.json());
    }
  } catch (_err) {
    // WebSocket loop will retry automatically.
  }
}

function connectWs() {
  const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
  const chipWs = document.getElementById("mon-chip-ws");
  monitorWs = new WebSocket(`${proto}//${window.location.host}/ws/monitor`);

  monitorWs.onopen = () => {
    chipWs.className = "chip good";
    chipWs.innerHTML = "監看連線 <b>已連線 (唯讀)</b>";
    sendSubscribe();
  };

  monitorWs.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data);
      if (msg.type === "status") updateStatus(msg);
      else if (msg.type === "nav") renderMap(msg);
      else if (msg.type === "vlm") updateVlm(msg.items || []);
      else if (msg.type === "image") updateImage(msg);
      else if (msg.type === "logs") updateLogs(msg);
    } catch (_err) {
      // Ignore malformed frames.
    }
  };

  monitorWs.onclose = () => {
    chipWs.className = "chip warn";
    chipWs.innerHTML = "監看連線 <b>重連中...</b>";
    setTimeout(connectWs, 1500);
  };
}

wireControls();
bootstrap();
connectWs();
