// Mission & 2D Map / Camera Preview tab.

const FOOTPRINT = [
  [-0.031, -0.095],
  [0.24, -0.095],
  [0.24, 0.095],
  [-0.031, 0.095],
];

export function initMissionTab(container, ctx) {
  container.innerHTML = `
    <div class="card">
      <h3>自主繞場控制 (AUTONOMOUS)</h3>
      <div class="row" style="margin-bottom:8px;">
        <label>目標圈數 <input id="m-laps" type="number" min="0" max="50" value="2" style="width:72px;" /></label>
        <label>方向
          <select id="m-dir">
            <option value="auto">auto (自動)</option>
            <option value="ccw">ccw (逆時針)</option>
            <option value="cw">cw (順時針)</option>
          </select>
        </label>
        <label><input id="m-vis" type="checkbox" /> 視覺事件</label>
        <label><input id="m-mcap" type="checkbox" /> 錄製 MCAP</label>
        <label><input id="m-strict" type="checkbox" /> 強制按住才走</label>
      </div>
      <div class="row">
        <button id="m-arm" class="btn btn-success" type="button">Arm &amp; Run 武裝啟動</button>
        <button id="m-hold-btn" class="btn btn-primary" type="button" hidden>按住自動行駛</button>
        <button id="m-stop" class="btn btn-danger" type="button">停止任務</button>
        <button id="m-export-map" class="btn" type="button">匯出地圖</button>
      </div>
      <div id="m-msg" class="mono" style="margin-top:6px;"></div>
    </div>

    <div class="card">
      <h3>即時 2D 地圖 / 光達 / 路徑 / 滾動目標</h3>
      <div class="canvas-box"><canvas id="nav-canvas" width="640" height="360"></canvas></div>
    </div>

    <div class="card">
      <div class="row" style="justify-content:space-between; margin-bottom:6px;">
        <h3 style="margin:0;">相機預覽 (/camera/image/compressed)</h3>
        <div class="row">
          <label><input id="cam-enable" type="checkbox" checked /> 啟用預覽</label>
          <select id="cam-fps">
            <option value="1">1 FPS</option>
            <option value="2">2 FPS</option>
            <option value="5" selected>5 FPS</option>
            <option value="10">10 FPS</option>
          </select>
        </div>
      </div>
      <img id="cam-img" class="cam-preview" alt="無影像" />
    </div>
  `;

  const msgEl = container.querySelector("#m-msg");
  const strictBox = container.querySelector("#m-strict");
  const holdBtn = container.querySelector("#m-hold-btn");
  const camEnable = container.querySelector("#cam-enable");
  const camFps = container.querySelector("#cam-fps");
  const camImg = container.querySelector("#cam-img");
  const canvas = container.querySelector("#nav-canvas");
  const g = canvas.getContext("2d");

  let latestMap = null;
  let holdTimer = null;

  strictBox.addEventListener("change", () => {
    holdBtn.hidden = !strictBox.checked;
    ctx.sendControl({
      type: "heartbeat",
      strict_hold: strictBox.checked,
      ts: performance.now(),
    });
  });

  function stopAutoHold() {
    const wasHolding = Boolean(holdTimer);
    if (holdTimer) {
      clearInterval(holdTimer);
      holdTimer = null;
    }
    if (wasHolding && strictBox.checked) {
      ctx.sendControl({ type: "heartbeat", holding: false, strict_hold: true, ts: performance.now() });
    }
  }

  holdBtn.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    stopAutoHold();
    ctx.sendControl({ type: "heartbeat", holding: true, strict_hold: true, ts: performance.now() });
    holdTimer = setInterval(() => {
      ctx.sendControl({ type: "heartbeat", holding: true, strict_hold: true, ts: performance.now() });
    }, 100);
  });
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) {
    document.addEventListener(ev, stopAutoHold);
  }

  container.querySelector("#m-arm").addEventListener("click", async () => {
    const payload = {
      target_laps: Number(container.querySelector("#m-laps").value || 2),
      direction: container.querySelector("#m-dir").value,
      visual_events_enabled: container.querySelector("#m-vis").checked,
      record_mcap: container.querySelector("#m-mcap").checked,
      strict_hold: strictBox.checked,
    };
    const res = await ctx.api("POST", "/api/mission/arm", payload);
    msgEl.textContent = res.ok ? `已武裝啟動 (${res.message})` : `啟動失敗: ${res.message}`;
  });

  container.querySelector("#m-stop").addEventListener("click", async () => {
    stopAutoHold();
    const res = await ctx.api("POST", "/api/mission/stop", {});
    msgEl.textContent = res.message || "已停止";
  });

  container.querySelector("#m-export-map").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/maps/export", {});
    msgEl.textContent = res.ok ? `已匯出地圖: ${res.name}` : `匯出失敗: ${res.message}`;
  });

  camEnable.addEventListener("change", () => ctx.refreshTelemetrySubscription());
  camFps.addEventListener("change", () => ctx.refreshTelemetrySubscription());

  function drawNav(frame) {
    if (frame.map) {
      const bin = atob(frame.map.cells_b64);
      const arr = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i += 1) arr[i] = bin.charCodeAt(i);
      latestMap = { ...frame.map, cells: arr };
    }

    const W = canvas.width;
    const H = canvas.height;
    g.fillStyle = "#0b0f14";
    g.fillRect(0, 0, W, H);

    const view = latestMap
      ? {
          ox: latestMap.origin_x,
          oy: latestMap.origin_y,
          wM: latestMap.width * latestMap.resolution,
          hM: latestMap.height * latestMap.resolution,
        }
      : { ox: -1.2, oy: -1.2, wM: 2.4, hM: 2.4 };

    const scale = Math.min((W - 20) / view.wM, (H - 20) / view.hM);
    const padX = (W - view.wM * scale) / 2;
    const padY = (H - view.hM * scale) / 2;
    const toPx = (wx, wy) => [
      padX + (wx - view.ox) * scale,
      H - padY - (wy - view.oy) * scale,
    ];

    if (latestMap) {
      const cellPx = Math.max(1, latestMap.resolution * scale);
      for (let y = 0; y < latestMap.height; y += 1) {
        for (let x = 0; x < latestMap.width; x += 1) {
          const v = latestMap.cells[y * latestMap.width + x];
          if (v === 128) continue;
          g.fillStyle = v === 255 ? "#e6edf3" : "#1b2430";
          const wx = latestMap.origin_x + x * latestMap.resolution;
          const wy = latestMap.origin_y + (y + 1) * latestMap.resolution;
          const [px, py] = toPx(wx, wy);
          g.fillRect(px, py, cellPx + 0.5, cellPx + 0.5);
        }
      }
    }

    if (frame.path && frame.path.length > 1) {
      g.strokeStyle = "#2f81f7";
      g.lineWidth = 2;
      g.beginPath();
      frame.path.forEach(([pxW, pyW], idx) => {
        const [px, py] = toPx(pxW, pyW);
        if (idx === 0) g.moveTo(px, py);
        else g.lineTo(px, py);
      });
      g.stroke();
    }

    if (frame.rolling_goal) {
      const [gx, gy] = toPx(frame.rolling_goal.x, frame.rolling_goal.y);
      g.fillStyle = "#f2cc60";
      g.beginPath();
      g.arc(gx, gy, 5, 0, Math.PI * 2);
      g.fill();
    }

    const pose = frame.pose;
    if (pose) {
      const c = Math.cos(pose.yaw);
      const s = Math.sin(pose.yaw);
      g.strokeStyle = "#2ea043";
      g.lineWidth = 2;
      g.beginPath();
      FOOTPRINT.forEach(([lx, ly], idx) => {
        const wx = pose.x + lx * c - ly * s;
        const wy = pose.y + lx * s + ly * c;
        const [px, py] = toPx(wx, wy);
        if (idx === 0) g.moveTo(px, py);
        else g.lineTo(px, py);
      });
      g.closePath();
      g.stroke();

      if (frame.scan && frame.scan.points) {
        g.fillStyle = "#ff6b6b";
        for (const [sx, sy] of frame.scan.points) {
          const wx = pose.x + sx * c - sy * s;
          const wy = pose.y + sx * s + sy * c;
          const [px, py] = toPx(wx, wy);
          g.fillRect(px - 1, py - 1, 2, 2);
        }
      }
    }
  }

  function onTelemetry(frame) {
    if (frame.type === "nav") {
      drawNav(frame);
    } else if (frame.type === "image" && frame.topic === "/camera/image/compressed") {
      const mime = frame.format && frame.format.includes("png") ? "image/png" : "image/jpeg";
      camImg.src = `data:${mime};base64,${frame.data_b64}`;
    }
  }

  function getSubscription() {
    const streams = ["status", "map", "scan", "path"];
    if (camEnable.checked) streams.push("camera");
    return {
      streams,
      image_topic: "/camera/image/compressed",
      image_fps: Number(camFps.value || 5),
    };
  }

  return { onTelemetry, getSubscription };
}
