// iOS Safari safe Web Audio oscillator alerts (plays even with silent switch via audioSession='playback').

let audioCtx = null;
let lastStopCode = "";
let stopRepeat = 0;

export function installAudioUnlock() {
  const unlock = () => {
    try {
      if (!audioCtx) {
        if (navigator.audioSession) {
          navigator.audioSession.type = "playback";
        }
        const Ctx = window.AudioContext || window.webkitAudioContext;
        if (Ctx) {
          audioCtx = new Ctx();
        }
      }
      if (audioCtx && audioCtx.state === "suspended") {
        audioCtx.resume();
      }
    } catch (_err) {
      audioCtx = null;
    }
  };
  for (const ev of ["pointerdown", "touchend", "click"]) {
    document.addEventListener(ev, unlock, { capture: true, passive: true });
  }
}

export function playAlarm(good = false) {
  try {
    if (navigator.vibrate) {
      navigator.vibrate(good ? 200 : [300, 100, 300]);
    }
  } catch (_err) {
    // unsupported
  }
  if (!audioCtx) return;
  const now = audioCtx.currentTime;
  const freqs = good ? [880] : [660, 440];
  freqs.forEach((freq, idx) => {
    const osc = audioCtx.createOscillator();
    const gain = audioCtx.createGain();
    const t0 = now + 0.3 * idx;
    osc.frequency.value = freq;
    gain.gain.setValueAtTime(0.0001, t0);
    gain.gain.exponentialRampToValueAtTime(0.5, t0 + 0.02);
    gain.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.25);
    osc.connect(gain);
    gain.connect(audioCtx.destination);
    osc.start(t0);
    osc.stop(t0 + 0.27);
  });
}

export function notifyStopReason(code, activeMode) {
  const normalized = (code || "").trim();
  if (!normalized || normalized === "NONE") {
    lastStopCode = "";
    stopRepeat = 0;
    return;
  }
  stopRepeat = normalized === lastStopCode ? stopRepeat + 1 : 1;
  lastStopCode = normalized;
  // Trigger on second consecutive observation so transient startup blips are suppressed.
  const isDone = normalized === "DONE" || normalized === "COMPLETED";
  if (stopRepeat === 2 && (activeMode === "AUTONOMOUS" || normalized === "ESTOP" || isDone)) {
    playAlarm(isDone);
  }
}
