// presenter page: slides with live data, demo buttons and manual driving (wasdqe)
//
// talks to the robot only through the public api (websocket /ws plus the http
// endpoints), so every drive command goes through the watchdog like in the
// app. live data is only polled while its slide is shown, the pi has enough
// to do. the look follows the team's slide deck (siemens palette, lidar sweep)

"use strict";

const $ = (id) => document.getElementById(id);
const fmt = (v, digits = 2) => Number(v || 0).toFixed(digits).replace(".", ",");
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const C = {
  deep: "#000028", deep2: "#0a0a3c", petrol: "#009999", petrolLight: "#00c1b6", bright: "#00ffb9",
  cyan: "#00e6dc", grey: "#b3b3be", grey2: "#7d8099", orange: "#ff9000", red: "#ff2640", yellow: "#ffd732",
};
const FONT = '"Siemens Sans", "Segoe UI", sans-serif';
const hasGsap = typeof window.gsap !== "undefined";

const live = { state: null, socket: null, connected: false, mock: false };

// --- stage: 1920x1080, scaled to the window ------------------------------------------
let stageScale = 1;
function fitStage() {
  stageScale = Math.min(innerWidth / 1920, innerHeight / 1080);
  $("stage").style.transform = `translate(-50%, -50%) scale(${stageScale})`;
}
fitStage();
window.addEventListener("resize", fitStage);

// pointer position in stage pixels relative to an element
function stagePoint(e, el) {
  const r = el.getBoundingClientRect();
  return [(e.clientX - r.left) / stageScale, (e.clientY - r.top) / stageScale];
}

// a 2d canvas sharp at the current scale; drawing happens in stage pixels
function canvas2d(canvas) {
  const ctx = canvas.getContext("2d");
  return () => {
    const ratio = Math.min((window.devicePixelRatio || 1) * stageScale, 2.5);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const bw = Math.round(w * ratio), bh = Math.round(h * ratio);
    if (canvas.width !== bw || canvas.height !== bh) { canvas.width = bw; canvas.height = bh; }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    return { ctx, w, h };
  };
}

// --- toasts -------------------------------------------------------------------------
const recentToasts = new Map();
function toast(text, level = "info", ms = 4000) {
  const now = Date.now();
  // the server repeats some alerts, show each only once in a while
  if (recentToasts.has(text) && now - recentToasts.get(text) < 3000) return;
  recentToasts.set(text, now);
  const el = document.createElement("div");
  el.className = `toast ${level}`;
  el.textContent = text;
  $("toasts").append(el);
  if (hasGsap) {
    gsap.fromTo(el, { x: 80, opacity: 0 }, { x: 0, opacity: 1, duration: 0.5, ease: "power3.out" });
    gsap.to(el, { x: 80, opacity: 0, duration: 0.4, delay: ms / 1000, ease: "power2.in", onComplete: () => el.remove() });
  } else {
    setTimeout(() => el.remove(), ms);
  }
}

// --- websocket ----------------------------------------------------------------------
function connect() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  let socket;
  try {
    socket = new WebSocket(`${proto}//${location.host}/ws`);
  } catch {
    setTimeout(connect, 2000);
    return;
  }
  live.socket = socket;
  socket.onopen = () => {
    live.connected = true;
    updateConnection();
  };
  socket.onclose = () => {
    live.connected = false;
    live.socket = null;
    updateConnection();
    setTimeout(connect, 1500);
  };
  socket.onerror = () => socket.close();
  socket.onmessage = (ev) => {
    let msg;
    try {
      msg = JSON.parse(ev.data);
    } catch {
      return;
    }
    if (msg.type === "state") {
      live.state = msg;
      live.mock = msg.driver === "mock";
      updateConnection();
      onState(msg);
    } else if (msg.type === "limits") {
      drive.limits = { vx: Number(msg.max_vx) || 0.4, vy: Number(msg.max_vy) || 0.4, omega: Number(msg.max_omega) || 1.5 };
    } else if (msg.type === "alert" && msg.text) {
      toast(msg.text, msg.level || "info", msg.level === "emergency" ? 8000 : 4000);
    } else if (msg.type === "error" && msg.text) {
      toast(msg.text, "warning");
    }
  };
}

function send(message, quiet = false) {
  if (!live.socket || live.socket.readyState !== WebSocket.OPEN) {
    if (!quiet) toast("Nicht mit Robi verbunden", "warning");
    return false;
  }
  live.socket.send(JSON.stringify(message));
  return true;
}

async function api(path, options = {}) {
  const opts = { ...options };
  if (opts.json !== undefined) {
    opts.method = opts.method || "POST";
    opts.headers = { "Content-Type": "application/json" };
    opts.body = JSON.stringify(opts.json);
    delete opts.json;
  }
  const response = await fetch(path, { cache: "no-store", ...opts });
  const type = response.headers.get("content-type") || "";
  const body = type.includes("json") ? await response.json() : null;
  if (!response.ok) {
    const reason = body && (body.fehler || body.detail || body.text);
    throw new Error(typeof reason === "string" ? reason : `HTTP ${response.status}`);
  }
  return body;
}

function updateConnection() {
  const el = $("conn");
  el.classList.toggle("on", !!(live.connected && live.state && !live.mock));
  el.classList.toggle("sim", !!(live.connected && live.state && live.mock));
  el.classList.toggle("off", !live.connected);
  const known = live.connected && live.state;
  $("conn-text").textContent = !live.connected ? "getrennt – verbinde …" : !known ? "verbunden …" : live.mock ? "Simulation" : "Live · Robi";
  $("title-live").innerHTML = !known
    ? "Verbinde mit Robi …"
    : live.mock
      ? "<b>●</b> Simulation läuft: alle Funktionen zum Ausprobieren"
      : `<b>●</b> Live mit Robi verbunden${battery.text ? ` · ${battery.text}` : ""}`;
  $("hb-sim").hidden = !live.mock;
}

// --- battery (diagnostics), only fetched on the first slides -----------------------
const battery = { text: "", at: 0 };
async function refreshBattery() {
  if (Date.now() - battery.at < 15000) return;
  battery.at = Date.now();
  try {
    const d = await api("/diagnose/status");
    const m = (d && d.messwerte) || {};
    const parts = [];
    if (m.akku_prozent != null) parts.push(`Akku ${Math.round(m.akku_prozent)} %`);
    if (m.akku_v != null) parts.push(`${fmt(m.akku_v, 1)} V`);
    battery.text = parts.join(" · ");
    $("hw-akku").textContent = battery.text ? `${battery.text}, Spannung wird überwacht` : "Spannung wird überwacht";
    updateConnection();
  } catch {
    // diagnostics are optional, the slide works without them
  }
}

// --- text splitting for the letter and word animations ----------------------------
function splitText() {
  for (const el of document.querySelectorAll(".split-chars")) {
    const text = el.textContent;
    el.setAttribute("aria-label", text);
    el.innerHTML = [...text].map((c) => `<span class="c" aria-hidden="true">${c === " " ? "&nbsp;" : escapeHtml(c)}</span>`).join("");
  }
  for (const el of document.querySelectorAll(".split-words")) {
    const words = el.textContent.trim().split(/\s+/);
    el.setAttribute("aria-label", el.textContent.trim());
    el.innerHTML = words.map((w) => `<span class="w" aria-hidden="true">${escapeHtml(w)}</span>`).join(" ");
  }
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
}

// numbers count up when they come into view
function countUp(root) {
  if (!hasGsap) return;
  for (const el of root.querySelectorAll("[data-count]")) {
    const target = Number(el.dataset.count);
    const digits = Number(el.dataset.decimals || 0);
    const box = { v: 0 };
    gsap.to(box, {
      v: target, duration: 1.4, ease: "power2.out",
      onUpdate: () => { el.textContent = digits ? fmt(box.v, digits) : Math.round(box.v).toLocaleString("de-DE"); },
    });
  }
}

// --- slides, steps and the lidar sweep transition ---------------------------------
const slides = [...document.querySelectorAll(".slide")];
const hooks = {};
let current = -1;
let shownSteps = 0;
const params = new URLSearchParams(location.search);
const SHOT = params.has("shot"); // screenshots: no transitions

function stepsOf(slide) {
  return [...slide.querySelectorAll("[data-step]")];
}

function showSteps(n, animate = true) {
  const steps = stepsOf(slides[current]);
  const before = shownSteps;
  shownSteps = clamp(n, 0, steps.length);
  steps.forEach((s, i) => {
    const show = i < shownSteps;
    s.classList.toggle("shown", show);
    s.classList.toggle("current", i === shownSteps - 1);
    if (!hasGsap) return;
    if (show && i >= before && animate && !SHOT) {
      gsap.fromTo(s, { opacity: 0, y: 26, filter: "blur(10px)" }, { opacity: 1, y: 0, filter: "blur(0px)", duration: 0.7, ease: "power3.out", clearProps: "filter,transform" });
      countUp(s);
    } else if (!show) {
      gsap.killTweensOf(s);
      gsap.set(s, { clearProps: "all" });
    }
  });
  const hook = hooks[slides[current].dataset.id];
  if (hook && hook.steps) hook.steps(shownSteps, before);
}

// --- interstitial between slides ---------------------------------------------------
// the old slide fades out, then on the empty stage the lidar scans the next slide:
// every ray stops at the first edge of its content and leaves a point, so its layout
// appears as a point cloud before the slide itself fades in on top
const scan = { active: false, pts: [], rects: [], words: [], rings: [], beam: null, cx: 960, cy: 540, dir: 1, lastP: 0, alpha: 0, text: 0, grid: 0, raf: 0, t0: 0 };
const SCAN_RAY_DEG = 0.15;
const SCAN_GLYPHS = "ABCDEFGHJKLMNOPQRSTUVWXYZ0123456789#%&<>/";
const MONO = "ui-monospace, Consolas, 'Courier New', monospace";

function sweepOrigin(slide) {
  return (slide.dataset.sweep || "50% 50%").split(" ").map((v, i) => (parseFloat(v) / 100) * (i ? 1080 : 1920));
}

function stageRect(el) {
  const sb = $("stage").getBoundingClientRect();
  const r = el.getBoundingClientRect();
  return [(r.left - sb.left) / stageScale, (r.top - sb.top) / stageScale, r.width / stageScale, r.height / stageScale];
}

// boxes of the visible content in stage pixels, plus the screen border as the room walls
function scanTargets(slide) {
  const out = [];
  const sel = "h1, h2, .kicker, .lead, p, li, .btn, button, .chip, .stat, .fact, .kb, .frame, .card, .part, .seg, .loc, .mode, .bubble, .phone, img, svg, .visual canvas";
  for (const el of slide.querySelectorAll(sel)) {
    const [x, y, w, h] = stageRect(el);
    if (w < 6 || h < 6 || x > 1920 || y > 1080 || x + w < 0 || y + h < 0) continue;
    out.push([x, y, w, h]);
    if (out.length > 140) break;
  }
  out.push([0, 0, 1920, 1080]);
  return out;
}

// the heading of the next slide, word by word, for the scrambled readout
function scanWords(slide) {
  const head = slide.querySelector("h1, h2");
  if (!head) return [];
  const cs = getComputedStyle(head);
  const parts = head.querySelectorAll(".w, .c");
  const list = parts.length ? [...parts] : [head];
  return list.map((el, i) => {
    const [x, y, w, h] = stageRect(el);
    return { x, y, w, h, text: el.textContent, font: `${cs.fontWeight} ${cs.fontSize} ${cs.fontFamily}`, spacing: cs.letterSpacing === "normal" ? "0px" : cs.letterSpacing, i };
  }).filter((w) => w.w > 0);
}

// distances along the ray to the first few box edges: the boxes act like glass,
// so the scan shows more of the layout than a real lidar would
const SCAN_HITS = 4;
function scanCast(cx, cy, dx, dy, rects) {
  const hits = [];
  for (const [x, y, w, h] of rects) {
    if (dx) {
      for (const ex of [x, x + w]) {
        const t = (ex - cx) / dx;
        if (t > 1) { const yy = cy + t * dy; if (yy >= y && yy <= y + h) hits.push(t); }
      }
    }
    if (dy) {
      for (const ey of [y, y + h]) {
        const t = (ey - cy) / dy;
        if (t > 1) { const xx = cx + t * dx; if (xx >= x && xx <= x + w) hits.push(t); }
      }
    }
  }
  return hits.sort((p, q) => p - q).slice(0, SCAN_HITS);
}

// 0 points up and runs clockwise; backwards the scan runs the other way
function scanAngle(p) {
  return -Math.PI / 2 + scan.dir * p * Math.PI * 2;
}

function scanAdvance(p) {
  const step = SCAN_RAY_DEG / 360;
  const now = performance.now();
  for (let q = scan.lastP; q < p; q += step) {
    const a = scanAngle(q);
    const dx = Math.cos(a), dy = Math.sin(a);
    scanCast(scan.cx, scan.cy, dx, dy, scan.rects).forEach((t, k) => {
      scan.pts.push({ x: scan.cx + dx * t, y: scan.cy + dy * t, t0: now, near: k === 0 });
    });
  }
  scan.lastP = Math.max(scan.lastP, p);
  scan.beam = p > 0 && p < 1 ? p : null;
  scanKick();
}

function scanKick() {
  if (!scan.raf) scan.raf = requestAnimationFrame(scanFrame);
}

function scanFrame() {
  scan.raf = 0;
  const ctx = $("sweep-line").getContext("2d");
  ctx.clearRect(0, 0, 1920, 1080);
  const now = performance.now();
  scan.rings = scan.rings.filter((r) => now - r.t0 < r.life);
  const { cx, cy } = scan;

  // range rings and a crosshair around the lidar
  if (scan.grid > 0.01) {
    ctx.strokeStyle = `rgba(0,193,182,${0.16 * scan.grid})`;
    ctx.lineWidth = 1;
    for (let r = 150; r < 2000; r += 150) {
      ctx.beginPath();
      ctx.arc(cx, cy, r * (0.6 + 0.4 * scan.grid), 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(cx - 2000, cy); ctx.lineTo(cx + 2000, cy);
    ctx.moveTo(cx, cy - 2000); ctx.lineTo(cx, cy + 2000);
    ctx.stroke();
    // a tick ring that turns with the head
    const spin = (now / 1000) * 1.5 * scan.dir;
    ctx.strokeStyle = `rgba(0,255,185,${0.6 * scan.grid})`;
    ctx.lineWidth = 2;
    for (let k = 0; k < 48; k++) {
      const a = spin + (k / 48) * Math.PI * 2;
      const r0 = k % 4 ? 30 : 24;
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * r0, cy + Math.sin(a) * r0);
      ctx.lineTo(cx + Math.cos(a) * 36, cy + Math.sin(a) * 36);
      ctx.stroke();
    }
  }

  ctx.globalCompositeOperation = "lighter";
  // trailing fan and beam
  if (scan.beam != null) {
    const a = scanAngle(scan.beam);
    const trail = 1.1 * scan.dir;
    const fan = ctx.createRadialGradient(cx, cy, 0, cx, cy, 1800);
    fan.addColorStop(0, "rgba(0,255,185,0.28)");
    fan.addColorStop(1, "rgba(0,255,185,0)");
    // the fan fades towards its tail in a few slices
    for (let k = 0; k < 6; k++) {
      ctx.globalAlpha = (1 - k / 6) * 0.55;
      const a0 = a - (trail * k) / 6, a1 = a - (trail * (k + 1)) / 6;
      ctx.fillStyle = fan;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, 1800, Math.min(a0, a1), Math.max(a0, a1));
      ctx.closePath();
      ctx.fill();
    }
    ctx.globalAlpha = 1;
    const g = ctx.createLinearGradient(cx, cy, cx + Math.cos(a) * 2200, cy + Math.sin(a) * 2200);
    g.addColorStop(0, "rgba(230,255,248,1)");
    g.addColorStop(0.4, "rgba(0,255,185,0.7)");
    g.addColorStop(1, "rgba(0,255,185,0)");
    ctx.strokeStyle = g;
    ctx.lineWidth = 3;
    ctx.shadowColor = C.bright;
    ctx.shadowBlur = 20;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(a) * 2200, cy + Math.sin(a) * 2200);
    ctx.stroke();
    ctx.shadowBlur = 0;
  }

  // the points stay while the slide forms: a white flash that cools down to green
  for (const pt of scan.pts) {
    const age = (now - pt.t0) / 1000;
    const flash = Math.max(0, 1 - age / 0.25);
    const a = scan.alpha * (0.75 + 0.25 * flash);
    ctx.fillStyle = flash > 0.5 ? `rgba(225,255,248,${a})` : `rgba(0,255,185,${a})`;
    const r = (pt.near ? 2.2 : 1.6) + 2 * flash;
    ctx.fillRect(pt.x - r / 2, pt.y - r / 2, r, r);
  }

  // echo rings
  for (const ring of scan.rings) {
    const k = (now - ring.t0) / ring.life;
    const e = 1 - Math.pow(1 - k, 3);
    ctx.strokeStyle = `rgba(0,255,185,${0.6 * (1 - k)})`;
    ctx.lineWidth = 1.5 + 8 * (1 - k);
    ctx.beginPath();
    ctx.arc(ring.x, ring.y, 20 + e * ring.r, 0, Math.PI * 2);
    ctx.stroke();
  }
  ctx.globalCompositeOperation = "source-over";

  // the lidar head
  if (scan.grid > 0.01) {
    ctx.fillStyle = `rgba(255,255,255,${scan.grid})`;
    ctx.beginPath();
    ctx.arc(cx, cy, 6, 0, Math.PI * 2);
    ctx.fill();
  }

  // the heading of the next slide decodes word by word where it will stand
  const since = (now - scan.t0) / 1000;
  ctx.textBaseline = "top";
  ctx.save();
  for (const w of scan.words) {
    const start = 0.45 + w.i * 0.07;
    if (since < start || scan.text <= 0.01) continue;
    const settle = clamp((since - start) / 0.45, 0, 1);
    const shown = Math.floor(settle * w.text.length);
    let text = w.text.slice(0, shown);
    for (let k = shown; k < w.text.length; k++) text += w.text[k] === " " ? " " : SCAN_GLYPHS[(Math.random() * SCAN_GLYPHS.length) | 0];
    ctx.font = w.font;
    ctx.letterSpacing = w.spacing;
    ctx.fillStyle = settle < 1 ? `rgba(0,255,185,${scan.text})` : `rgba(235,255,250,${scan.text})`;
    // line boxes of the heading start a bit above the glyphs
    ctx.fillText(text, w.x, w.y + w.h * 0.12);
  }
  ctx.restore();

  // live readout next to the head
  if (scan.grid > 0.01) {
    const deg = Math.round((scan.beam == null ? 1 : scan.beam) * 360);
    const tx = clamp(cx + 52, 150, 1600), ty = clamp(cy + 40, 120, 1000);
    ctx.font = `600 17px ${MONO}`;
    ctx.fillStyle = `rgba(0,255,185,${0.9 * scan.grid})`;
    ctx.fillText(`LIDAR-SCAN  ${String(deg).padStart(3, " ")}°`, tx, ty);
    ctx.fillStyle = `rgba(179,179,190,${0.8 * scan.grid})`;
    ctx.fillText(`${scan.pts.length.toLocaleString("de-DE")} Punkte`, tx, ty + 24);
  }

  if (scan.active || scan.rings.length) scanKick();
  else ctx.clearRect(0, 0, 1920, 1080);
}

let scanTimeline = null;
function interstitial(previous, slide, forward, onDone) {
  if (scanTimeline) scanTimeline.kill();
  [scan.cx, scan.cy] = sweepOrigin(slide);
  scan.dir = forward ? 1 : -1;
  scan.pts = [];
  scan.lastP = 0;
  scan.beam = null;
  scan.alpha = 1;
  scan.text = 1;
  scan.grid = 0;
  scan.rects = scanTargets(slide);
  scan.words = scanWords(slide);
  scan.active = true;
  scan.t0 = performance.now() + 250;
  gsap.set(slide, { opacity: 0 });
  const turn = forward ? 1.0 : 0.85;
  const box = { p: 0 };
  const tl = gsap.timeline({
    onComplete: () => { scan.active = false; scanTimeline = null; onDone(); },
  });
  scanTimeline = tl;
  tl.to(previous, { opacity: 0, scale: 0.98, duration: 0.25, ease: "power1.in", transformOrigin: "50% 50%" }, 0)
    .add(() => {
      previous.classList.remove("leaving");
      gsap.set(previous, { clearProps: "opacity,transform" });
      scan.rings.push({ x: scan.cx, y: scan.cy, t0: performance.now(), life: 600, r: 160 });
    }, 0.25)
    .to(scan, { grid: 1, duration: 0.35, ease: "power2.out" }, 0.2)
    .to(box, { p: 1, duration: turn, ease: "power1.inOut", onUpdate: () => scanAdvance(box.p) }, 0.25)
    .add(() => {
      scanAdvance(1);
      scan.rings.push({ x: scan.cx, y: scan.cy, t0: performance.now(), life: 900, r: 2000 });
    }, 0.25 + turn)
    // the slide forms where its points are, then the points and the rings go
    .to(slide, { opacity: 1, duration: 0.5, ease: "power2.out" }, 0.25 + turn - 0.1)
    .to(scan, { text: 0, duration: 0.25, ease: "power1.out" }, 0.25 + turn - 0.1)
    .to(scan, { alpha: 0, grid: 0, duration: 0.6, ease: "power2.in" }, 0.25 + turn);
  scanKick();
  return 0.25 + turn - 0.05;
}

// entry choreography of a slide
function introduce(slide, delay = 0, scanned = false) {
  if (!hasGsap || SHOT) return;
  const q = (sel) => [...slide.querySelectorAll(sel)];
  const tl = gsap.timeline({ delay, defaults: { ease: "power3.out" } });
  const kicker = q(".kicker");
  const words = q(".split-words .w");
  const chars = q(".split-chars .c");
  const rest = q(".copy > :not(.kicker):not(h2):not([data-step]), .overlay-copy > :not(.kicker):not(h2), .title-text > :not(.kicker):not(h1), .lead, .arch-head");
  const visual = q(".visual, .map-note");
  if (kicker.length) tl.fromTo(kicker, { x: -40, opacity: 0 }, { x: 0, opacity: 1, duration: 0.6 }, 0.15);
  if (chars.length) {
    if (scanned) tl.fromTo(chars, { opacity: 0 }, { opacity: 1, duration: 0.35, stagger: 0.03 }, 0);
    else tl.fromTo(chars, { yPercent: 110, opacity: 0, rotate: 8 }, { yPercent: 0, opacity: 1, rotate: 0, duration: 1.1, stagger: 0.08, ease: "back.out(1.7)" }, 0.2);
  }
  if (words.length) {
    if (scanned) tl.fromTo(words, { opacity: 0 }, { opacity: 1, duration: 0.35, stagger: 0.03 }, 0);
    else tl.fromTo(words, { y: 24, opacity: 0 }, { y: 0, opacity: 1, duration: 0.8, stagger: 0.04 }, 0.25);
  }
  if (rest.length) tl.fromTo(rest, { y: 28, opacity: 0 }, { y: 0, opacity: 1, duration: 0.8, stagger: 0.07, clearProps: "transform" }, 0.5);
  if (visual.length) tl.fromTo(visual, { opacity: 0, scale: 0.96 }, { opacity: 1, scale: 1, duration: 1.1, clearProps: "transform" }, 0.35);
  const chips = q(".recap .chip, .title-text .chips .chip");
  if (chips.length) tl.fromTo(chips, { y: 20, opacity: 0, scale: 0.8 }, { y: 0, opacity: 1, scale: 1, duration: 0.5, stagger: 0.06, ease: "back.out(2)" }, 0.9);
  countUp(slide.querySelector(".copy") || slide);
}

function go(index, allSteps = false) {
  index = clamp(index, 0, slides.length - 1);
  if (index === current) return;
  const previous = slides[current];
  const forward = index > current;
  if (previous) {
    const hook = hooks[previous.dataset.id];
    if (hook && hook.leave) hook.leave();
    previous.classList.remove("on");
    // only the slide we just left stays visible while it fades
    slides.forEach((s) => { if (s !== previous) s.classList.remove("leaving"); });
    previous.classList.add("leaving");
  }
  current = index;
  const slide = slides[index];
  // a slide that comes back quickly must not keep an old tween
  if (hasGsap) {
    for (const s of slides) if (s !== previous) { gsap.killTweensOf(s); gsap.set(s, { clearProps: "transform,opacity" }); }
  }
  slide.classList.add("on");
  const hook = hooks[slide.dataset.id];
  if (hook && hook.enter) hook.enter();
  shownSteps = 0;
  showSteps(allSteps ? stepsOf(slide).length : 0, false);

  let delay = 0;
  const scanned = Boolean(previous && hasGsap && !SHOT);
  if (scanned) {
    delay = interstitial(previous, slide, forward, () => {});
    // the dot grid drifts a little per slide, which gives depth
    gsap.to(".bg-dots", { backgroundPosition: `${-index * 46}px ${index * 12}px`, duration: 1.6, ease: "sine.inOut" });
  } else if (previous) {
    previous.classList.remove("leaving");
  }
  introduce(slide, delay, scanned);

  [...$("dots").children].forEach((d, i) => {
    d.classList.toggle("on", i === index);
    d.classList.toggle("seen", i < index);
  });
  $("pager-n").textContent = index + 1;
  const chapter = $("chapter");
  if (hasGsap && chapter.textContent !== slide.dataset.chapter) {
    gsap.fromTo(chapter, { opacity: 0, y: 10 }, { opacity: 1, y: 0, duration: 0.6, delay: 0.3 });
  }
  chapter.textContent = slide.dataset.chapter || "";
  const progress = `${((index + 1) / slides.length) * 100}%`;
  if (hasGsap) gsap.to($("progress"), { width: progress, duration: 0.8, ease: "power3.inOut" });
  else $("progress").style.width = progress;
  history.replaceState(null, "", `${location.search}#${index + 1}`);
}

function next() {
  if (shownSteps < stepsOf(slides[current]).length) showSteps(shownSteps + 1);
  else go(current + 1);
}

function prev() {
  if (shownSteps > 0) showSteps(shownSteps - 1);
  else go(current - 1, true);
}

function buildDots() {
  const dots = $("dots");
  slides.forEach((s, i) => {
    const b = document.createElement("button");
    const title = s.querySelector("h1, h2");
    b.title = title ? (title.getAttribute("aria-label") || title.textContent) : `Folie ${i + 1}`;
    b.addEventListener("click", () => go(i, true));
    dots.append(b);
  });
  $("pager-total").textContent = slides.length;
}

// --- manual driving: hold w a s d q e on any slide -------------------------------
// tame speeds for a room full of people, shift goes faster
// the server caps everything again (limits message, watchdog)
const DRIVE_SPEED_MPS = 0.2;
const DRIVE_FAST_MPS = 0.4;
const DRIVE_TURN_RADPS = 0.8;
const DRIVE_FAST_TURN_RADPS = 1.5;
const DRIVE_SEND_HZ = 10;
const DRIVE_KEYS = ["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE"];

const drive = {
  keys: new Set(),
  fast: false,
  timer: null,
  limits: { vx: 0.4, vy: 0.4, omega: 1.5 },
  command: { vx: 0, vy: 0, omega: 0 },
};

function driveCommand() {
  const k = drive.keys;
  const v = drive.fast ? DRIVE_FAST_MPS : DRIVE_SPEED_MPS;
  const w = drive.fast ? DRIVE_FAST_TURN_RADPS : DRIVE_TURN_RADPS;
  const axis = (pos, neg) => (k.has(pos) ? 1 : 0) - (k.has(neg) ? 1 : 0);
  return {
    vx: clamp(axis("KeyW", "KeyS") * v, -drive.limits.vx, drive.limits.vx),
    vy: clamp(axis("KeyA", "KeyD") * v, -drive.limits.vy, drive.limits.vy),
    omega: clamp(axis("KeyQ", "KeyE") * w, -drive.limits.omega, drive.limits.omega),
  };
}

function driveTick() {
  drive.command = driveCommand();
  send({ type: "drive", ...drive.command }, true);
}

function driveUpdate() {
  const active = drive.keys.size > 0;
  if (active && !drive.timer) {
    if (!live.connected) toast("Nicht mit Robi verbunden", "warning");
    driveTick();
    drive.timer = setInterval(driveTick, 1000 / DRIVE_SEND_HZ);
  } else if (active) {
    // direction changed: send right away instead of waiting for the next tick
    driveTick();
  } else if (drive.timer) {
    clearInterval(drive.timer);
    drive.timer = null;
    drive.command = { vx: 0, vy: 0, omega: 0 };
    // released: stand still now, not only when the dead man's switch runs out
    send({ type: "drive", vx: 0, vy: 0, omega: 0 }, true);
  }
  driveHud();
}

function driveRelease() {
  if (!drive.keys.size) return;
  drive.keys.clear();
  driveUpdate();
}

function driveHud() {
  for (const el of document.querySelectorAll("[data-key]")) el.classList.toggle("down", drive.keys.has(el.dataset.key));
  const hud = $("drive-hud");
  const active = drive.keys.size > 0;
  hud.classList.toggle("active", active);
  const c = drive.command;
  const parts = [];
  if (c.vx) parts.push(c.vx > 0 ? "vor" : "zurück");
  if (c.vy) parts.push(c.vy > 0 ? "links" : "rechts");
  if (c.omega) parts.push(c.omega > 0 ? "dreht links" : "dreht rechts");
  const speed = Math.hypot(c.vx, c.vy);
  $("hud-title").textContent = active ? (drive.fast ? "Fährt · schnell" : "Fährt") : "Steuern";
  $("hud-speed").textContent = active ? `${parts.join(", ")}${speed ? ` · ${fmt(speed, 2)} m/s` : ""}` : "W A S D · Q E halten";
}

// a lost keyup (window switch, alt-tab) must never leave the robot driving
window.addEventListener("blur", driveRelease);
document.addEventListener("visibilitychange", () => { if (document.hidden) driveRelease(); });

// --- keyboard ------------------------------------------------------------------------
function emergencyStop() {
  const button = $("estop");
  driveRelease();
  if (hasGsap) gsap.fromTo(button, { scale: 0.85 }, { scale: 1, duration: 0.6, ease: "elastic.out(1.2, 0.4)" });
  // stop ends drives, autonomy and interaction; the healthbot has its own stop
  if (send({ type: "stop" })) {
    send({ type: "health_stop" });
    toast("Gestoppt", "warning", 2000);
  }
}

document.addEventListener("keydown", (e) => {
  if (e.key === "Escape") {
    e.preventDefault();
    emergencyStop();
    return;
  }
  const typing = e.target.closest && e.target.closest("input, textarea");
  if (typing || e.ctrlKey || e.altKey || e.metaKey) return;
  if (DRIVE_KEYS.includes(e.code)) {
    e.preventDefault();
    drive.fast = e.shiftKey;
    if (e.repeat && drive.keys.has(e.code)) return;
    drive.keys.add(e.code);
    driveUpdate();
    return;
  }
  if (e.key === "Shift") {
    drive.fast = true;
    if (drive.keys.size) driveUpdate();
    return;
  }
  if (e.repeat) return;
  if (["ArrowRight", "ArrowDown", "PageDown", " ", "n"].includes(e.key)) {
    e.preventDefault();
    next();
  } else if (["ArrowLeft", "ArrowUp", "PageUp", "p", "Backspace"].includes(e.key)) {
    e.preventDefault();
    prev();
  } else if (e.key === "Home") {
    go(0);
  } else if (e.key === "End") {
    go(slides.length - 1, true);
  } else if (e.key === "f" || e.key === "F") {
    toggleFullscreen();
  }
});

document.addEventListener("keyup", (e) => {
  if (DRIVE_KEYS.includes(e.code)) {
    drive.keys.delete(e.code);
    driveUpdate();
  } else if (e.key === "Shift") {
    drive.fast = false;
    if (drive.keys.size) driveUpdate();
  }
});

function toggleFullscreen() {
  if (document.fullscreenElement) document.exitFullscreen();
  else document.documentElement.requestFullscreen().catch(() => {});
}

// swipe on touch screens, but not on canvases (those rotate the 3d views)
let swipe = null;
document.addEventListener("pointerdown", (e) => {
  if (e.pointerType !== "touch" || e.target.closest("canvas, button, input, .frame")) return;
  swipe = { x: e.clientX, y: e.clientY };
});
document.addEventListener("pointerup", (e) => {
  if (!swipe) return;
  const dx = e.clientX - swipe.x, dy = e.clientY - swipe.y;
  swipe = null;
  if (Math.abs(dx) > 70 && Math.abs(dx) > Math.abs(dy) * 1.5) (dx < 0 ? next : prev)();
});

// click feedback: a ripple from the pointer
function flash(button, e) {
  if (!hasGsap) return;
  const dot = document.createElement("span");
  dot.className = "ripple";
  const [x, y] = e && e.clientX ? stagePoint(e, button) : [button.offsetWidth / 2, button.offsetHeight / 2];
  dot.style.left = `${x}px`;
  dot.style.top = `${y}px`;
  button.append(dot);
  gsap.fromTo(dot, { scale: 0, opacity: 0.8 }, { scale: 26, opacity: 0, duration: 0.7, ease: "power2.out", onComplete: () => dot.remove() });
}

document.addEventListener("click", (e) => {
  const button = e.target.closest("button");
  if (!button) return;
  if (button.classList.contains("act")) flash(button, e);
  if (button.dataset.cmd) send(JSON.parse(button.dataset.cmd));
  else if (button.dataset.say) send({ type: "say", text: button.dataset.say });
  button.blur();
});

$("estop").addEventListener("click", emergencyStop);
$("fullscreen").addEventListener("click", toggleFullscreen);

// --- shared helpers ------------------------------------------------------------------
// the 3d model moves with the robot; while keys are held the command leads, so it reacts at once
const motion = { vx: 0, vy: 0, omega: 0 };

function robotStage(canvasId, opts = {}) {
  const canvas = $(canvasId);
  let scene;
  try {
    scene = new Robot3D.Scene3D(canvas, { pixelScale: () => stageScale, ...opts });
  } catch (err) {
    canvas.replaceWith(Object.assign(document.createElement("div"), {
      className: "frame-empty", textContent: "3D-Ansicht braucht WebGL",
    }));
    return null;
  }
  const robot = Robot3D.buildRobot(scene);
  scene.root.add(robot.node);
  const floor = opts.floor === false ? null : Robot3D.addFloor(scene, opts.floorRadius || 0.45);
  return { scene, robot, floor };
}

function tiltDegrees() {
  const t = live.state && live.state.kamera_neigung;
  return t && t.winkel != null ? Number(t.winkel) : null;
}

// poll an endpoint while a slide is shown; skips a beat while a request is still running
function poller(fn, ms) {
  let timer = null, busy = false;
  const tick = async () => {
    if (busy) return;
    busy = true;
    try {
      await fn();
    } catch {
      // the next tick tries again
    } finally {
      busy = false;
    }
  };
  return {
    start() {
      if (timer) return;
      tick();
      timer = setInterval(tick, ms);
    },
    stop() {
      clearInterval(timer);
      timer = null;
    },
  };
}

// the robot seen from above like in the slide deck: body, lidar dome, heading
function drawRobotIcon(ctx, x, y, heading, size = 26, color = C.bright) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-heading);
  ctx.shadowColor = color;
  ctx.shadowBlur = size * 0.8;
  ctx.fillStyle = C.deep;
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  const L = size, W = size * 0.78;
  ctx.beginPath();
  if (ctx.roundRect) ctx.roundRect(-L / 2, -W / 2, L, W, size * 0.16);
  else ctx.rect(-L / 2, -W / 2, L, W);
  ctx.fill();
  ctx.stroke();
  ctx.shadowBlur = 0;
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(size * 0.08, 0, size * 0.17, 0, Math.PI * 2);
  ctx.fill();
  ctx.beginPath();
  ctx.moveTo(L / 2 + size * 0.18, 0);
  ctx.lineTo(L / 2 - size * 0.02, -size * 0.14);
  ctx.lineTo(L / 2 - size * 0.02, size * 0.14);
  ctx.fill();
  ctx.restore();
}

const easeInOut = (t) => { t = clamp(t, 0, 1); return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2; };

function b64bytes(b64) {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

// --- 0: title: the lidar uncovers the office map robi drew itself ------------------
(() => {
  const canvas = $("c-titel");
  const surface = canvas2d(canvas);
  const AREA = { x: 900, y: 90, w: 960, h: 780 };
  let prepared = null, t = 0;

  function prepare() {
    const M = window.X3_MAP;
    if (!M) return null;
    const cells = b64bytes(M.cells);
    const world = (c, r) => [M.origin[0] + (c + 0.5) * M.res, M.origin[1] + (r + 0.5) * M.res];
    let c0 = M.w, c1 = 0, r0 = M.h, r1 = 0;
    for (let r = 0; r < M.h; r++) {
      for (let c = 0; c < M.w; c++) {
        if (cells[r * M.w + c] === 2) continue;
        c0 = Math.min(c0, c); c1 = Math.max(c1, c); r0 = Math.min(r0, r); r1 = Math.max(r1, r);
      }
    }
    const [x0, y0] = world(c0, r0), [x1, y1] = world(c1, r1);
    const s = Math.min((AREA.w - 80) / (x1 - x0), (AREA.h - 80) / (y1 - y0));
    const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
    const px = (x, y) => [AREA.x + AREA.w / 2 + (x - mx) * s, AREA.y + AREA.h / 2 - (y - my) * s];
    const [sx, sy] = px(M.start[0], M.start[1]);
    const walls = [], free = [];
    for (let r = 0; r < M.h; r++) {
      for (let c = 0; c < M.w; c++) {
        const v = cells[r * M.w + c];
        if (v === 2) continue;
        const [x, y] = px(...world(c, r));
        if (v === 1) {
          let a = Math.atan2(y - sy, x - sx) + Math.PI / 2;
          if (a < 0) a += Math.PI * 2;
          walls.push({ x, y, a });
        } else if ((r + c) % 2 === 0) {
          let a = Math.atan2(y - sy, x - sx) + Math.PI / 2;
          if (a < 0) a += Math.PI * 2;
          free.push({ x, y, a });
        }
      }
    }
    $("title-cells").textContent = `${M.w} × ${M.h}`;
    return { walls, free, sx, sy, cell: Math.max(1.6, M.res * s * 1.1), trail: (M.trail || []).map((p) => px(p[0], p[1])) };
  }

  const SWEEP = 2.6, TRAIL_T0 = 2.8, TRAIL_DUR = 7;
  function draw(dt) {
    if (!prepared) prepared = prepare();
    const { ctx, w, h } = surface();
    ctx.clearRect(0, 0, w, h);
    if (!prepared) return;
    t += dt;
    const P = prepared;
    const sweep = Math.min(1, easeInOut(t / SWEEP)) * Math.PI * 2;
    const idle = t > SWEEP ? ((t - SWEEP) * 0.9) % (Math.PI * 2) : -1;
    // free space as a faint floor
    ctx.fillStyle = "rgba(0,153,153,0.07)";
    for (const f of P.free) if (f.a <= sweep) ctx.fillRect(f.x - P.cell, f.y - P.cell, P.cell * 2, P.cell * 2);
    // walls: revealed by the first sweep, then lit up again by the idle beam
    for (const wl of P.walls) {
      if (wl.a > sweep) continue;
      const since = t < SWEEP ? sweep - wl.a : (idle - wl.a + Math.PI * 4) % (Math.PI * 2);
      const glow = Math.max(0, 1 - since / 1.2);
      ctx.fillStyle = glow > 0.02 ? `rgba(0,255,185,${0.35 + 0.65 * glow})` : "rgba(0,193,182,0.45)";
      const s = P.cell * (1 + glow * 0.6);
      ctx.fillRect(wl.x - s / 2, wl.y - s / 2, s, s);
    }
    // beam
    const beamA = t < SWEEP ? sweep : idle;
    if (t > 0.15) {
      const a = beamA - Math.PI / 2;
      const grad = ctx.createRadialGradient(P.sx, P.sy, 0, P.sx, P.sy, 900);
      grad.addColorStop(0, "rgba(0,255,185,0.28)");
      grad.addColorStop(1, "rgba(0,255,185,0)");
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.moveTo(P.sx, P.sy);
      ctx.arc(P.sx, P.sy, 900, a - 0.5, a, false);
      ctx.closePath();
      ctx.fill();
    }
    // recorded trail, then robi at its end
    const tp = easeInOut((t - TRAIL_T0) / TRAIL_DUR);
    if (tp > 0 && P.trail.length > 1) {
      const n = Math.max(2, Math.floor(tp * P.trail.length));
      ctx.strokeStyle = "rgba(0,230,220,0.85)";
      ctx.lineWidth = 2.2;
      ctx.lineJoin = "round";
      ctx.shadowColor = C.cyan;
      ctx.shadowBlur = 8;
      ctx.beginPath();
      ctx.moveTo(...P.trail[0]);
      for (let i = 1; i < n; i++) ctx.lineTo(...P.trail[i]);
      ctx.stroke();
      ctx.shadowBlur = 0;
      const a = P.trail[n - 1], b = P.trail[Math.max(0, n - 4)];
      drawRobotIcon(ctx, a[0], a[1], Math.atan2(-(a[1] - b[1]), a[0] - b[0]), 26);
    } else {
      ctx.fillStyle = C.bright;
      ctx.shadowColor = C.bright;
      ctx.shadowBlur = 20;
      ctx.beginPath();
      ctx.arc(P.sx, P.sy, 6 + Math.sin(t * 6) * 1.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.shadowBlur = 0;
    }
  }

  hooks.titel = {
    enter() {
      t = SHOT ? 30 : 0;
      refreshBattery();
    },
    frame: draw,
  };
})();

// --- 1: hardware with callouts, the camera flies to each part --------------------
(() => {
  let stage = null;
  const HOME = { dist: 0.62, target: [0, 0, 0.1] };
  const items = [...document.querySelectorAll('.slide[data-id="hardware"] .parts li')];
  const labels = items.map((li) => {
    const el = document.createElement("div");
    el.className = "callout";
    el.textContent = li.querySelector("b").textContent;
    el.hidden = true;
    $("hw-labels").append(el);
    return el;
  });
  let shown = 0;

  function focus(anchor) {
    if (!stage || !hasGsap) return;
    const cam = stage.scene.camera;
    const goal = anchor
      ? { dist: 0.46, target: [anchor[0] * 0.55, anchor[1] * 0.55, 0.06 + anchor[2] * 0.5] }
      : HOME;
    gsap.to(cam, { dist: goal.dist, duration: 1.3, ease: "power3.inOut", overwrite: "auto" });
    gsap.to(cam.target, { 0: goal.target[0], 1: goal.target[1], 2: goal.target[2], duration: 1.3, ease: "power3.inOut", overwrite: "auto" });
  }

  hooks.hardware = {
    enter() {
      if (!stage) stage = robotStage("c-hardware", { dist: HOME.dist, pitch: 0.42, yaw: -0.8, target: HOME.target.slice(), autoRotate: 0.18 });
      refreshBattery();
    },
    steps(n) {
      shown = n;
      labels.forEach((l, i) => {
        l.classList.toggle("hot", i === n - 1);
        if (i < n && l.hidden) {
          l.hidden = false;
          if (hasGsap) gsap.fromTo(l, { scale: 0.4, opacity: 0 }, { scale: 1, opacity: 1, duration: 0.6, ease: "back.out(2.2)" });
        }
        if (i >= n) l.hidden = true;
      });
      // all parts shown: step back to the whole robot
      if (n > 0 && n < items.length) focus(Robot3D && stage && stage.robot.anchors[items[n - 1].dataset.anchor]);
      else focus(null);
    },
    frame(dt) {
      if (!stage) return;
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 7.5, tiltDegrees());
      stage.scene.render(dt);
      const svg = $("hw-lines");
      const w = stage.scene.width, h = stage.scene.height;
      // labels go into a left and a right column so they never stack on top of each other
      const placed = [];
      items.forEach((li, i) => {
        if (i >= shown) return;
        const a = stage.robot.anchors[li.dataset.anchor];
        const p = a && stage.scene.project(...a);
        if (!p) return;
        const left = p.x < w / 2;
        const lw = labels[i].offsetWidth || 160, lh = labels[i].offsetHeight || 34;
        const lx = left ? clamp(p.x - 110 - lw / 2, lw / 2 + 6, w / 2 - lw / 2) : clamp(p.x + 110 + lw / 2, w / 2 + lw / 2, w - lw / 2 - 6);
        placed.push({ i, p, left, lx, ly: p.y - 36, lh });
      });
      for (const side of [true, false]) {
        const col = placed.filter((c) => c.left === side).sort((a, b) => a.ly - b.ly);
        // push apart top-down, then pull back up if the column ran off the bottom
        for (let k = 1; k < col.length; k++) {
          const gap = (col[k - 1].lh + col[k].lh) / 2 + 12;
          col[k].ly = Math.max(col[k].ly, col[k - 1].ly + gap);
        }
        for (let k = col.length - 1; k >= 0; k--) {
          const limit = k === col.length - 1 ? h - col[k].lh / 2 - 6 : col[k + 1].ly - (col[k].lh + col[k + 1].lh) / 2 - 12;
          col[k].ly = Math.max(col[k].lh / 2 + 6, Math.min(col[k].ly, limit));
        }
      }
      let lines = "";
      for (const c of placed) {
        labels[c.i].style.left = `${c.lx}px`;
        labels[c.i].style.top = `${c.ly}px`;
        lines += `<line x1="${c.p.x}" y1="${c.p.y}" x2="${c.lx}" y2="${c.ly}"/><circle cx="${c.p.x}" cy="${c.p.y}" r="4"/>`;
      }
      svg.innerHTML = lines;
    },
  };
})();

// --- 2: architecture wires, drawn column by column --------------------------------
(() => {
  const links = [
    ["app", "server"], ["pres", "server"], ["esp", "server"], ["tg", "server"],
    ["server", "nav"], ["server", "ki"], ["server", "voice"], ["server", "health"],
    ["nav", "guard"], ["health", "guard"], ["guard", "motors"],
    ["lidar", "nav"], ["cams", "ki"], ["mic", "voice"],
  ];
  const cols = [...document.querySelectorAll('.slide[data-id="architektur"] .arch-col')];
  const colOf = (name) => cols.findIndex((c) => c.querySelector(`[data-node="${name}"]`));
  let drawn = new Set();

  function draw(n, animate) {
    const svg = $("arch-wires");
    const box = svg.getBoundingClientRect();
    if (!box.width) return;
    const w = box.width / stageScale, h = box.height / stageScale;
    svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
    const center = (name) => {
      const r = document.querySelector(`[data-node="${name}"]`).getBoundingClientRect();
      return { l: (r.left - box.left) / stageScale, r: (r.right - box.left) / stageScale, y: (r.top - box.top + r.height / 2) / stageScale, x: (r.left - box.left + r.width / 2) / stageScale };
    };
    let html = "";
    const fresh = [];
    links.forEach(([from, to], i) => {
      if (colOf(from) >= n || colOf(to) >= n) return;
      const a = center(from), b = center(to);
      const forward = b.x > a.x;
      const x1 = forward ? a.r : a.l, x2 = forward ? b.l : b.r;
      const mid = (x1 + x2) / 2;
      const d = `M${x1},${a.y} C${mid},${a.y} ${mid},${b.y} ${x2},${b.y}`;
      html += `<path data-i="${i}" d="${d}"/><path class="flow" d="${d}"/>`;
      if (!drawn.has(i)) fresh.push(i);
    });
    svg.innerHTML = html;
    drawn = new Set(links.map((_, i) => i).filter((i) => svg.querySelector(`[data-i="${i}"]`)));
    if (!animate || !hasGsap) return;
    for (const i of fresh) {
      const p = svg.querySelector(`[data-i="${i}"]`);
      const len = p.getTotalLength();
      gsap.fromTo(p, { strokeDasharray: len, strokeDashoffset: len }, { strokeDashoffset: 0, duration: 0.9, ease: "power2.out", clearProps: "strokeDasharray,strokeDashoffset" });
    }
  }
  let shown = 0;
  hooks.architektur = {
    enter() { drawn = new Set(); },
    steps(n) {
      shown = n;
      // wait until the column has slid into place, the wires attach to its boxes
      setTimeout(() => draw(n, true), 720);
    },
  };
  window.addEventListener("resize", () => {
    if (slides[current] && slides[current].dataset.id === "architektur") draw(shown, false);
  });
})();

// --- 3: driving ---------------------------------------------------------------------
(() => {
  let stage = null, arrow = null, heading = 0;
  hooks.fahren = {
    enter() {
      if (!stage) {
        stage = robotStage("c-fahren", { dist: 0.85, pitch: 0.62, yaw: -2.2, target: [0, 0, 0.05], autoRotate: 0 });
        if (stage) {
          arrow = Robot3D.buildArrow(stage.scene);
          stage.robot.node.add(arrow);
        }
      }
    },
    frame(dt) {
      if (!stage) return;
      const { M4 } = Robot3D;
      // the model turns like the robot, so a pirouette is visible
      heading += motion.omega * dt;
      stage.robot.node.local = M4.rotation(0, 0, 1, heading);
      const speed = Math.hypot(motion.vx, motion.vy);
      arrow.visible = speed > 0.02;
      if (arrow.visible) {
        const len = 0.18 + speed * 0.6;
        arrow.local = M4.multiply(M4.translation(0, 0, 0.002), M4.multiply(M4.rotation(0, 0, 1, Math.atan2(motion.vy, motion.vx)), M4.scaling(len, len * 0.9, 1)));
      }
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 7.5, tiltDegrees());
      stage.scene.render(dt);
    },
  };
})();

// --- 4: lidar, top view like the slide deck, fed with the live scan ----------------
(() => {
  const canvas = $("c-lidar");
  const surface = canvas2d(canvas);
  const N = 720; // half degree bins
  const latest = new Float32Array(N); // newest scan, binned
  const ranges = new Float32Array(N); // what the beam has painted
  const seen = new Float32Array(N).fill(-99);
  const SLOW = 0.45; // revolutions per second on screen, the real sensor does 7.5
  let t = 0, sweep = 0, range = 4, nearest = null, hasScan = false;

  const scan = poller(async () => {
    const d = await api("/lidar/scan");
    if (!d || !Array.isArray(d.punkte)) return;
    latest.fill(0);
    let valid = 0;
    nearest = null;
    const dists = [];
    for (const [deg, dist] of d.punkte) {
      if (!(dist > 0.05) || dist > 12) continue;
      valid++;
      dists.push(dist);
      const i = ((Math.round(deg * 2) % N) + N) % N;
      if (!latest[i] || dist < latest[i]) latest[i] = dist;
      if (!nearest || dist < nearest[1]) nearest = [deg, dist];
    }
    hasScan = true;
    $("li-points").textContent = valid.toLocaleString("de-DE");
    $("li-near").textContent = nearest ? `${fmt(nearest[1], 2)} m` : "–";
    if (dists.length) {
      dists.sort((a, b) => a - b);
      const target = clamp(dists[Math.floor((dists.length - 1) * 0.97)] * 1.08, 1.5, 8);
      range += (target - range) * 0.25;
    }
    $("li-note").textContent = live.mock ? "Simulierter Lidar · Zeitlupe" : "Live vom Lidar · Zeitlupe, echt 7,5 Umdrehungen pro Sekunde";
  }, 150);

  function draw(dt) {
    const { ctx, w, h } = surface();
    ctx.clearRect(0, 0, w, h);
    t += dt;
    const stripH = 150;
    const viewH = h - stripH - 40;
    const cx = w / 2, cy = viewH / 2 + 10;
    const R = Math.min(w / 2, viewH / 2) - 10;
    const s = R / range;
    // the beam paints the newest scan bin by bin
    const before = sweep;
    sweep += dt * SLOW * Math.PI * 2;
    const from = Math.floor((before / (Math.PI * 2)) * N), to = Math.floor((sweep / (Math.PI * 2)) * N);
    for (let k = from + 1; k <= to && k - from <= N; k++) {
      const i = ((k % N) + N) % N;
      ranges[i] = latest[i];
      seen[i] = t;
    }
    // range rings and spokes
    ctx.lineWidth = 1;
    ctx.font = `15px ${FONT}`;
    ctx.textAlign = "left";
    for (let m = 1; m <= Math.floor(range); m++) {
      ctx.strokeStyle = "rgba(0,193,182,0.14)";
      ctx.beginPath(); ctx.arc(cx, cy, m * s, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = "rgba(125,128,153,0.8)";
      ctx.fillText(`${m} m`, cx + 6, cy - m * s - 6);
    }
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      ctx.strokeStyle = "rgba(0,193,182,0.06)";
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(a) * R, cy + Math.sin(a) * R); ctx.stroke();
    }
    // front up, left left: screen angle of a lidar angle
    const toXY = (deg, d) => {
      const a = (deg * Math.PI) / 180;
      return [cx - Math.sin(a) * d * s, cy - Math.cos(a) * d * s];
    };
    // sweep fan, counter-clockwise like the lidar angles
    const beamDeg = ((sweep / (Math.PI * 2)) * 360) % 360;
    const screenA = -Math.PI / 2 - (beamDeg * Math.PI) / 180;
    const fan = ctx.createRadialGradient(cx, cy, 0, cx, cy, R);
    fan.addColorStop(0, "rgba(0,255,185,0.15)");
    fan.addColorStop(1, "rgba(0,255,185,0.02)");
    ctx.fillStyle = fan;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.arc(cx, cy, R, screenA, screenA + 0.55);
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = "rgba(0,255,185,0.75)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(screenA) * R, cy + Math.sin(screenA) * R);
    ctx.stroke();
    // points, fading with age
    for (let i = 0; i < N; i++) {
      const d = ranges[i];
      if (!d || d > range * 1.05) continue;
      const age = t - seen[i];
      const alpha = Math.max(0.18, 1 - age * SLOW * 0.85);
      const [x, y] = toXY(i / 2, d);
      if (age < 0.25) {
        ctx.fillStyle = `rgba(0,255,185,${0.25 * (1 - age * 4)})`;
        ctx.fillRect(x - 6, y - 6, 12, 12);
      }
      ctx.fillStyle = `rgba(0,255,185,${alpha})`;
      ctx.fillRect(x - 2.5, y - 2.5, 5, 5);
    }
    // collision guard around the robot
    const coll = (live.state && live.state.collision) || {};
    if (coll.enabled) {
      const r = (Number(coll.distance) || 0.35) * s;
      ctx.strokeStyle = coll.blockiert ? C.red : "rgba(255,144,0,0.65)";
      ctx.setLineDash([6, 6]);
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
    }
    // nearest obstacle
    if (nearest && nearest[1] <= range) {
      const [x, y] = toXY(nearest[0], nearest[1]);
      ctx.strokeStyle = "rgba(255,144,0,0.9)";
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 5]);
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(x, y); ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(x, y, 10 + Math.sin(t * 6) * 2, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = C.orange;
      ctx.font = `600 16px ${FONT}`;
      ctx.fillText(`${fmt(nearest[1], 2)} m`, x + 14, y - 10);
    }
    drawRobotIcon(ctx, cx, cy, Math.PI / 2, Math.max(22, 0.32 * s));
    if (!hasScan) {
      ctx.fillStyle = C.grey2;
      ctx.font = `20px ${FONT}`;
      ctx.textAlign = "center";
      ctx.fillText("Warte auf den Lidar …", cx, cy + 60);
    }

    // the scan as the robot receives it: one distance per angle
    const sy = h - 30, sh = stripH - 30;
    ctx.textAlign = "left";
    ctx.fillStyle = C.grey2;
    ctx.font = `16px ${FONT}`;
    ctx.fillText("Was im Roboter ankommt: ein Abstand pro Winkel, 0° bis 359°", 0, sy - sh - 12);
    const bw = w / N;
    for (let i = 0; i < N; i++) {
      const d = ranges[i];
      const bh = Math.min(1, d / 6) * sh;
      ctx.fillStyle = d ? C.petrolLight : "rgba(125,128,153,0.25)";
      ctx.fillRect(i * bw, sy - (d ? bh : 3), Math.max(1, bw - 0.4), d ? bh : 3);
    }
    const si = ((Math.floor((sweep / (Math.PI * 2)) * N) % N) + N) % N;
    ctx.fillStyle = "#fff";
    ctx.fillRect(si * bw, sy - sh, 1.5, sh);
    ctx.fillStyle = C.grey2;
    ctx.font = `14px ${FONT}`;
    [["0° vorne", 0], ["90° links", 0.25], ["180° hinten", 0.5], ["270° rechts", 0.75]].forEach(([label, f]) => {
      ctx.textAlign = f === 0 ? "left" : "center";
      ctx.fillText(label, f * w, sy + 20);
    });
  }

  hooks.lidar = {
    enter() { scan.start(); },
    leave() { scan.stop(); },
    frame: draw,
  };
  $("li-toggle").addEventListener("click", () => {
    const c = live.state && live.state.collision;
    send({ type: "collision", enabled: !(c && c.enabled) });
  });
})();

// --- 5: map with goal drives and "Hier stehe ich" -----------------------------------
(() => {
  const canvas = $("c-karte");
  const surface = canvas2d(canvas);
  const view = new MapView(1, 1);
  let socket = null, map = null, glow = null, info = null, fitted = false, ripples = [];
  let mode = "ziel", ghost = null, scanPts = [], userView = false, pan = null, press = null, reveal = 0;

  // siemens map: unknown transparent, free space faint petrol, walls bright
  function buildMap(payload) {
    const i = payload.info || {};
    const width = Number(i.width || 0), height = Number(i.height || 0);
    if (!width || !height || !payload.data_b64) return null;
    const binary = atob(payload.data_b64);
    if (binary.length !== width * height) return null;
    const c = document.createElement("canvas");
    c.width = width; c.height = height;
    const g = c.getContext("2d");
    const img = g.createImageData(width, height);
    const walls = document.createElement("canvas");
    walls.width = width; walls.height = height;
    const wg = walls.getContext("2d");
    const wimg = wg.createImageData(width, height);
    let x0 = width, y0 = height, x1 = 0, y1 = 0;
    for (let y = 0; y < height; y++) {
      const row = (height - 1 - y) * width;
      for (let x = 0; x < width; x++) {
        const raw = binary.charCodeAt(row + x);
        const occ = raw > 127 ? raw - 256 : raw;
        const k = (y * width + x) * 4;
        if (occ < 0) continue;
        x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
        if (occ >= 65) {
          img.data[k] = 0; img.data[k + 1] = 225; img.data[k + 2] = 205; img.data[k + 3] = 255;
          wimg.data[k] = 0; wimg.data[k + 1] = 255; wimg.data[k + 2] = 185; wimg.data[k + 3] = 255;
        } else if (occ <= 19) {
          img.data[k] = 0; img.data[k + 1] = 153; img.data[k + 2] = 153; img.data[k + 3] = 34;
        } else {
          img.data[k] = 60; img.data[k + 1] = 60; img.data[k + 2] = 110; img.data[k + 3] = 40;
        }
      }
    }
    g.putImageData(img, 0, 0);
    wg.putImageData(wimg, 0, 0);
    const origin = (i.origin && i.origin.position) || { x: 0, y: 0 };
    const res = Number(i.resolution);
    const m = { image: c, width, height, resolution: res, x0: Number(origin.x), y0: Number(origin.y) };
    m.known = x1 >= x0
      ? [m.x0 + x0 * res, m.y0 + (height - 1 - y1) * res, m.x0 + (x1 + 1) * res, m.y0 + (height - y0) * res]
      : null;
    return { map: m, walls };
  }

  function open() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    socket = new WebSocket(`${proto}//${location.host}/api/mapping/ws`);
    socket.onmessage = (ev) => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      if (msg.type === "map" && msg.data) {
        const built = buildMap(msg.data);
        if (built) {
          const first = !map;
          map = built.map;
          glow = built.walls;
          if (first) { fitted = false; reveal = 0; }
        }
      } else if (msg.type === "ortung") {
        info = msg.data;
        updateLocalization();
      }
    };
    socket.onclose = () => {
      if (socket && slides[current] && slides[current].dataset.id === "karte") setTimeout(() => { if (socket) open(); }, 2000);
    };
  }

  // the live scan, drawn at the believed pose (and at the ghost while placing it)
  const scan = poller(async () => {
    const d = await api("/lidar/scan");
    if (!d || !Array.isArray(d.punkte)) return;
    scanPts = d.punkte.filter((p, i) => p[1] > 0.05 && p[1] < 12 && i % 2 === 0);
  }, 250);

  function robotPose() {
    const o = info || {};
    return (o.ortung && o.ortung.pose) || (live.state && live.state.karte && live.state.karte.pose) || null;
  }

  function drawScan(ctx, pose, color) {
    const a0 = ((pose.winkel || 0) * Math.PI) / 180;
    ctx.fillStyle = color;
    for (const [deg, d] of scanPts) {
      const a = a0 + (deg * Math.PI) / 180;
      const [x, y] = view.toCanvas(pose.x + Math.cos(a) * d, pose.y + Math.sin(a) * d);
      ctx.fillRect(x - 2, y - 2, 4, 4);
    }
  }

  function draw(dt) {
    const { ctx, w, h } = surface();
    if (view.width !== w || view.height !== h) { view.width = w; view.height = h; if (!userView) fitted = false; }
    ctx.clearRect(0, 0, w, h);
    if (!map) {
      ctx.fillStyle = C.grey2;
      ctx.font = `22px ${FONT}`;
      ctx.textAlign = "center";
      ctx.fillText("Noch keine Karte: Robi muss erst einmal herumfahren.", w / 2, h / 2);
      return;
    }
    if (!fitted) {
      if (map.known) view.fit(...map.known, 0.9); else view.fitMap(map);
      fitted = true;
    }
    reveal = Math.min(1, reveal + dt * 0.7);
    const [left, top] = view.toCanvas(map.x0, map.y0 + map.height * map.resolution);
    const size = map.resolution * view.scale;
    const now = performance.now();
    ctx.save();
    // the map unfolds from the robot on the first look
    const pose = robotPose();
    if (reveal < 1) {
      const [ox, oy] = pose ? view.toCanvas(pose.x, pose.y) : [w / 2, h / 2];
      ctx.beginPath();
      ctx.arc(ox, oy, easeInOut(reveal) * Math.hypot(w, h), 0, Math.PI * 2);
      ctx.clip();
    }
    // nearest neighbour only when zoomed in, scaled down it would drop whole rows of wall cells
    ctx.imageSmoothingEnabled = size * stageScale < 3;
    ctx.save();
    ctx.filter = "blur(5px)";
    ctx.globalAlpha = 0.7;
    ctx.drawImage(glow, left, top, map.width * size, map.height * size);
    ctx.restore();
    ctx.drawImage(map.image, left, top, map.width * size, map.height * size);
    ctx.restore();

    const o = info || {};
    // trail
    const trail = o.spur || [];
    if (trail.length > 1) {
      ctx.strokeStyle = "rgba(0,230,220,0.5)";
      ctx.lineWidth = 2;
      ctx.lineJoin = "round";
      ctx.beginPath();
      trail.forEach((p, i) => { const [x, y] = view.toCanvas(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
    }
    // planned route with flowing dashes
    const route = o.fahrt || {};
    if (route.aktiv && Array.isArray(route.weg) && route.weg.length > 1) {
      ctx.strokeStyle = C.bright;
      ctx.lineWidth = 3;
      ctx.shadowColor = C.bright;
      ctx.shadowBlur = 10;
      ctx.setLineDash([10, 8]);
      ctx.lineDashOffset = -now / 40;
      ctx.beginPath();
      route.weg.forEach((p, i) => { const [x, y] = view.toCanvas(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.shadowBlur = 0;
    }
    if (route.aktiv && Array.isArray(route.ziel)) {
      const [x, y] = view.toCanvas(route.ziel[0], route.ziel[1]);
      const pulse = (now / 900) % 1;
      ctx.strokeStyle = `rgba(0,255,185,${1 - pulse})`;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(x, y, 8 + pulse * 26, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = C.bright;
      ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI * 2); ctx.fill();
    }
    // click ripples
    ripples = ripples.filter((r) => now - r.t < 900);
    for (const r of ripples) {
      const k = (now - r.t) / 900;
      ctx.strokeStyle = r.color.replace("A", String(1 - k));
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(r.x, r.y, 6 + k * 46, 0, Math.PI * 2); ctx.stroke();
    }
    // robot with its live scan: if the green dots sit on the walls, the pose is right
    const sure = !!(o.ortung && o.ortung.sicher);
    if (pose) {
      drawScan(ctx, pose, sure ? "rgba(0,255,185,0.75)" : "rgba(255,144,0,0.6)");
      const [x, y] = view.toCanvas(pose.x, pose.y);
      const halo = ctx.createRadialGradient(x, y, 0, x, y, 50);
      halo.addColorStop(0, sure ? "rgba(0,255,185,0.35)" : "rgba(255,144,0,0.35)");
      halo.addColorStop(1, "rgba(0,0,0,0)");
      ctx.fillStyle = halo;
      ctx.beginPath(); ctx.arc(x, y, 50, 0, Math.PI * 2); ctx.fill();
      drawRobotIcon(ctx, x, y, ((pose.winkel || 0) * Math.PI) / 180, Math.max(24, 0.32 * view.scale), sure ? C.bright : C.orange);
    }
    // ghost while placing the pose: the scan shows where it would fit
    if (ghost) {
      const gp = { x: ghost.x, y: ghost.y, winkel: ghost.winkel ?? (pose ? pose.winkel : 0) };
      drawScan(ctx, gp, "rgba(255,255,255,0.85)");
      const [x, y] = view.toCanvas(gp.x, gp.y);
      drawRobotIcon(ctx, x, y, (gp.winkel * Math.PI) / 180, Math.max(24, 0.32 * view.scale), "#ffffff");
      ctx.strokeStyle = "rgba(255,255,255,0.5)";
      ctx.setLineDash([4, 6]);
      ctx.beginPath(); ctx.arc(x, y, 34, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  function updateLocalization() {
    const o = (info && info.ortung) || {};
    const k = (live.state && live.state.karte) || {};
    const hasMap = !!(map || k.name || o.karte);
    const sure = !!o.sicher;
    const searching = !!o.sucht;
    const loc = $("loc");
    loc.classList.toggle("ok", sure);
    loc.classList.toggle("search", !sure && searching);
    loc.classList.toggle("lost", hasMap && !sure && !searching);
    $("loc-title").textContent = !hasMap ? "Keine Karte" : sure ? "Ortung sicher" : searching ? "Sucht seine Position …" : "Ortung unsicher";
    $("loc-text").textContent = o.text || k.text || (hasMap ? "" : "Robi muss erst eine Karte zeichnen");
    $("loc-share").textContent = o.anteil != null ? `${Math.round(o.anteil * 100)} %` : "";
    $("loc-share").title = "Anteil der Lidar-Punkte, die auf eine Wand der Karte treffen";
    $("lost-banner").hidden = !(info && hasMap && map && !sure && mode !== "pose");
  }

  function updateStatus() {
    const k = live.state && live.state.karte;
    const el = $("map-status");
    if (!k) { el.textContent = "Keine Karte geladen"; return; }
    let text = "";
    const f = k.fahrt || {};
    if (f.aktiv) text = `Fährt${f.rest_m != null ? `, noch ${fmt(f.rest_m, 1)} m` : ""}${f.wartet ? `: ${f.wartet}` : ""}`;
    else if (f.grund) text = `Letzte Fahrt: ${f.grund}`;
    el.textContent = text;
    el.classList.toggle("warn", !k.sicher);
    if (!info) updateLocalization();
  }

  function setMode(next) {
    mode = next;
    document.querySelectorAll("#map-modes .mode").forEach((b) => b.classList.toggle("on", b.dataset.mode === mode));
    canvas.classList.toggle("pose", mode === "pose");
    $("map-note").textContent = mode === "pose"
      ? "Auf Robis Platz drücken, in Blickrichtung ziehen, loslassen"
      : "Klick = Ziel · Mausrad zoomt · Rechts ziehen verschiebt · Rechtsklick: ganze Karte";
    updateLocalization();
  }
  document.querySelectorAll("#map-modes .mode").forEach((b) => b.addEventListener("click", () => setMode(b.dataset.mode)));
  $("lost-help").addEventListener("click", () => setMode("pose"));

  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("pointerdown", (e) => {
    if (!map) return;
    const [cx, cy] = stagePoint(e, canvas);
    canvas.setPointerCapture(e.pointerId);
    if (e.button === 2 || e.button === 1) {
      pan = { x: cx, y: cy, mx: view.mx, my: view.my };
      return;
    }
    press = { x: cx, y: cy };
    if (mode === "pose") {
      const [x, y] = view.toWorld(cx, cy);
      ghost = { x, y, winkel: null, sx: cx, sy: cy };
    }
  });
  canvas.addEventListener("pointermove", (e) => {
    const [cx, cy] = stagePoint(e, canvas);
    if (pan) {
      view.mx = pan.mx - (cx - pan.x) / view.scale;
      view.my = pan.my + (cy - pan.y) / view.scale;
      userView = true;
      return;
    }
    if (ghost && Math.hypot(cx - ghost.sx, cy - ghost.sy) > 14) {
      ghost.winkel = (Math.atan2(-(cy - ghost.sy), cx - ghost.sx) * 180) / Math.PI;
    }
  });
  canvas.addEventListener("pointerup", (e) => {
    if (pan) {
      // a right click without dragging shows the whole map again
      const [ux, uy] = stagePoint(e, canvas);
      if (Math.hypot(ux - pan.x, uy - pan.y) < 4) { userView = false; fitted = false; }
      pan = null;
      return;
    }
    if (!map || e.button !== 0) return;
    const [cx, cy] = stagePoint(e, canvas);
    if (mode === "pose" && ghost) {
      const message = { type: "map_pose", x: Math.round(ghost.x * 100) / 100, y: Math.round(ghost.y * 100) / 100 };
      if (ghost.winkel != null) message.winkel = Math.round(ghost.winkel);
      ripples.push({ x: ghost.sx, y: ghost.sy, t: performance.now(), color: "rgba(255,255,255,A)" });
      if (send(message)) toast("Position gezeigt: Robi sucht sich dort", "info", 3000);
      ghost = null;
      setMode("ziel");
      return;
    }
    // a left drag is a slip, not a goal
    const moved = press && Math.hypot(cx - press.x, cy - press.y) > 14;
    press = null;
    if (moved) return;
    const [x, y] = view.toWorld(cx, cy);
    ripples.push({ x: cx, y: cy, t: performance.now(), color: "rgba(0,255,185,A)" });
    send({ type: "goto", x: Math.round(x * 100) / 100, y: Math.round(y * 100) / 100 });
  });
  canvas.addEventListener("pointercancel", () => { pan = null; ghost = null; press = null; });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const [cx, cy] = stagePoint(e, canvas);
    const [wx, wy] = view.toWorld(cx, cy);
    view.scale = clamp(view.scale * Math.exp(-e.deltaY * 0.0015), 5, 600);
    // keep the point under the cursor in place
    const [nx, ny] = view.toWorld(cx, cy);
    view.mx += wx - nx;
    view.my += wy - ny;
    userView = true;
  }, { passive: false });

  hooks.karte = {
    enter() {
      if (!socket) open();
      scan.start();
      reveal = 0;
      updateLocalization();
    },
    leave() {
      // the mapping page counts as a watcher of goal drives; close it so it does not linger
      const s = socket;
      socket = null;
      if (s) s.close();
      scan.stop();
      ghost = null;
    },
    frame: draw,
    state: updateStatus,
  };
})();

// --- 6: 3d room: recorded office scan or the live model ---------------------------
(() => {
  let stage = null, cloud = null, data = null, realColors = true, status = null, refresh = null, robotNode = null;
  let source = "aufnahme", recorded = null, loadingRecorded = null, chosen = false;

  function heightColor(z, zmax) {
    const t = clamp(z / Math.max(0.5, zmax), 0, 1);
    // petrol at the floor to bright green at the top, like the slide deck
    return [0, 0.6 + 0.4 * t, 0.6 + 0.125 * t];
  }

  function apply() {
    if (!stage || !data) return;
    const n = data.pos.length / 3;
    const col = new Float32Array(n * 4);
    for (let i = 0; i < n; i++) {
      const c = realColors && data.rgb[i * 4 + 3] ? data.rgb.subarray(i * 4, i * 4 + 3) : heightColor(data.pos[i * 3 + 2], data.zmax);
      col[i * 4] = c[0]; col[i * 4 + 1] = c[1]; col[i * 4 + 2] = c[2]; col[i * 4 + 3] = data.alpha ? data.alpha[i] : 1;
    }
    stage.scene.setCloud(cloud, data.pos, col);
    cloud.size = data.voxel * 1.4;
  }

  // frame the camera on the data and let it grow from the floor
  function present() {
    const p = data.pos;
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity, zmax = 0;
    for (let i = 0; i < p.length; i += 3) {
      x0 = Math.min(x0, p[i]); x1 = Math.max(x1, p[i]);
      y0 = Math.min(y0, p[i + 1]); y1 = Math.max(y1, p[i + 1]);
      zmax = Math.max(zmax, p[i + 2]);
    }
    data.zmax = zmax;
    if (!isFinite(x0)) return;
    const cam = stage.scene.camera;
    cam.target = [(x0 + x1) / 2, (y0 + y1) / 2, 0.3];
    cam.maxDist = 40;
    const dist = clamp(Math.max(x1 - x0, y1 - y0) * 1.05, 2, 25);
    if (hasGsap && !SHOT) {
      cam.dist = dist * 1.6;
      cam.pitch = 1.2;
      gsap.to(cam, { dist, pitch: 0.72, duration: 2.6, ease: "power3.inOut" });
      cloud.reveal = 0;
      gsap.to(cloud, { reveal: zmax + 0.2, duration: 2.8, ease: "power1.inOut", delay: 0.3 });
    } else {
      cam.dist = dist;
      cam.pitch = 0.72;
      cloud.reveal = 1e6;
    }
  }

  function loadScript(src) {
    return new Promise((resolve, reject) => {
      const el = document.createElement("script");
      el.src = src;
      el.onload = resolve;
      el.onerror = reject;
      document.head.append(el);
    });
  }

  // the colored voxel scan of the office from 24.11., 140000 points
  async function loadRecorded() {
    if (recorded) return recorded;
    if (!loadingRecorded) loadingRecorded = loadScript("/static/presenter-data/office-cloud.js");
    $("r3-status").textContent = "Lade Aufnahme …";
    await loadingRecorded;
    const D = window.X3_CLOUD;
    const raw = new Int16Array(b64bytes(D.pos).buffer);
    const rgbBytes = b64bytes(D.rgb);
    const n = D.n;
    let mx = 0, my = 0;
    for (let i = 0; i < n; i++) { mx += raw[i * 3]; my += raw[i * 3 + 1]; }
    mx /= n; my /= n;
    const pos = new Float32Array(n * 3), rgb = new Float32Array(n * 4);
    for (let i = 0; i < n; i++) {
      pos[i * 3] = (raw[i * 3] - mx) / 100;
      pos[i * 3 + 1] = (raw[i * 3 + 1] - my) / 100;
      pos[i * 3 + 2] = raw[i * 3 + 2] / 100;
      // slight lift so the dark office colours survive the deep blue background
      for (let k = 0; k < 3; k++) rgb[i * 4 + k] = Math.min(1, (rgbBytes[i * 3 + k] / 255) * 1.15 + 0.04);
      rgb[i * 4 + 3] = 1;
    }
    recorded = { pos, rgb, voxel: D.voxel, kind: "aufnahme", count: n, colored: n };
    window.X3_CLOUD = null;
    return recorded;
  }

  async function loadBlocks() {
    status = await api("/api/mapping/raum3d");
    $("r3-rec").classList.toggle("on", !!status.aufnahme);
    $("r3-rec").textContent = status.aufnahme ? "● Aufnahme läuft" : "● 3D-Aufnahme";
    if (!status.verfuegbar || !status.anzahl) return null;
    const response = await fetch("/api/mapping/raum3d/bloecke", { cache: "no-store" });
    if (!response.ok) return null;
    const buf = await response.arrayBuffer();
    const dv = new DataView(buf);
    const n = Math.floor(buf.byteLength / 16);
    const voxel = Number(status.voxel_m) || 0.03;
    const pos = new Float32Array(n * 3), rgb = new Float32Array(n * 4);
    let colored = 0;
    for (let i = 0; i < n; i++) {
      const o = i * 16;
      pos[i * 3] = (dv.getInt16(o, true) + 0.5) * voxel;
      pos[i * 3 + 1] = (dv.getInt16(o + 2, true) + 0.5) * voxel;
      pos[i * 3 + 2] = (dv.getInt16(o + 4, true) + 0.5) * voxel;
      rgb[i * 4] = dv.getUint8(o + 8) / 255;
      rgb[i * 4 + 1] = dv.getUint8(o + 9) / 255;
      rgb[i * 4 + 2] = dv.getUint8(o + 10) / 255;
      rgb[i * 4 + 3] = dv.getUint8(o + 11) ? 1 : 0;
      if (rgb[i * 4 + 3]) colored++;
    }
    return { pos, rgb, voxel, kind: "live", count: n, colored, text: status.text || `3D-Modell der Karte „${status.karte || "?"}“` };
  }

  // without a 3d recording: extrude the walls of the 2d map, so there is something to see
  async function loadPreview() {
    let payload;
    try { payload = await api("/api/mapping/map"); } catch { payload = null; }
    if (!payload || !payload.data_b64) return null;
    const i = payload.info, width = i.width, height = i.height, res = Number(i.resolution);
    const ox = Number(i.origin.position.x), oy = Number(i.origin.position.y);
    const binary = atob(payload.data_b64);
    const pos = [], rgb = [], alpha = [];
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const raw = binary.charCodeAt(y * width + x);
        const occ = raw > 127 ? raw - 256 : raw;
        const wx = ox + (x + 0.5) * res, wy = oy + (y + 0.5) * res;
        if (occ >= 65) {
          for (let z = res / 2; z < 0.9; z += res) { pos.push(wx, wy, z); rgb.push(0, 0, 0, 0); alpha.push(1); }
        } else if (occ >= 0 && occ <= 19 && (x + y) % 2 === 0) {
          pos.push(wx, wy, 0); rgb.push(0, 0.5, 0.5, 1); alpha.push(0.35);
        }
      }
    }
    return { pos: new Float32Array(pos), rgb: new Float32Array(rgb), alpha, voxel: res, kind: "vorschau", count: null, colored: null,
      text: "Vorschau aus der 2D-Karte. Mit „3D-Aufnahme“ entsteht beim Fahren das echte Modell." };
  }

  function show(next, frame = true) {
    data = next;
    $("r3-count").textContent = next.count != null ? next.count.toLocaleString("de-DE") : "–";
    $("r3-color").textContent = next.count ? `${Math.round((next.colored / next.count) * 100)} %` : "–";
    $("r3-status").textContent = next.kind === "aufnahme" ? "Echter Scan unseres Büros vom 24.11., aufgenommen beim Fahren." : next.text;
    if (frame) present();
    else data.zmax = data.zmax || 2;
    apply();
  }

  async function load(frame = true) {
    try {
      if (source === "aufnahme") {
        show(await loadRecorded(), frame);
        return;
      }
      let next = null;
      try { next = await loadBlocks(); } catch { next = null; }
      if (!next && (!data || data.kind !== "live")) next = await loadPreview();
      if (next) show(next, frame && (!data || data.kind !== next.kind || frame === "force"));
      else if (!data) $("r3-status").textContent = "Noch keine Karte: erst kartieren, dann entsteht das 3D-Modell.";
    } catch (err) {
      $("r3-status").textContent = `3D-Modell nicht geladen: ${err.message}`;
    }
  }

  function setSource(next) {
    source = next;
    document.querySelectorAll("#r3-source button").forEach((b) => b.classList.toggle("on", b.dataset.src === source));
    $("r3-rec").hidden = source !== "live";
    data = null;
    load("force");
  }
  document.querySelectorAll("#r3-source button").forEach((b) => b.addEventListener("click", () => setSource(b.dataset.src)));

  hooks.raum3d = {
    async enter() {
      if (!stage) {
        try {
          const scene = new Robot3D.Scene3D($("c-raum3d"), { pixelScale: () => stageScale, dist: 14, pitch: 0.72, yaw: -0.6, target: [0, 0, 0.3], autoRotate: 0.1, minDist: 0.5, maxDist: 40 });
          cloud = scene.createCloud({ size: 0.04, soft: 0.25 });
          const robot = Robot3D.buildRobot(scene);
          robotNode = robot.node;
          scene.root.add(robotNode);
          stage = { scene, robot };
        } catch {
          $("r3-status").textContent = "3D-Ansicht braucht WebGL";
          return;
        }
      }
      // a live recording beats the stored one, the first time the slide is shown
      if (!chosen) {
        chosen = true;
        try {
          const s = await api("/api/mapping/raum3d");
          if (s && s.verfuegbar && s.anzahl > 2000) { setSource("live"); return; }
        } catch {
          // no live model, the recording it is
        }
        setSource("aufnahme");
      } else if (data) {
        present();
      } else {
        load("force");
      }
      refresh = setInterval(() => { if (source === "live" && status && status.aufnahme) load(false); }, 4000);
    },
    leave() { clearInterval(refresh); },
    frame(dt) {
      if (!stage) return;
      // the robot stands where it is in the map, twice its size so it can be found
      const k = live.state && live.state.karte;
      const pose = k && k.pose;
      robotNode.visible = !!pose && source === "live";
      if (robotNode.visible) {
        const { M4 } = Robot3D;
        robotNode.local = M4.multiply(M4.translation(pose.x, pose.y, 0), M4.multiply(M4.rotation(0, 0, 1, (pose.winkel * Math.PI) / 180), M4.scaling(2, 2, 2)));
      }
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 7.5, tiltDegrees());
      stage.scene.render(dt);
    },
  };

  $("r3-rec").hidden = true;
  $("r3-colors").addEventListener("click", () => {
    realColors = !realColors;
    $("r3-colors").textContent = realColors ? "Farben: echt" : "Farben: Höhe";
    apply();
  });
  $("r3-rec").addEventListener("click", async () => {
    try {
      await api("/api/mapping/raum3d/aufnahme", { json: { aktiv: !(status && status.aufnahme) } });
      await load(false);
    } catch (err) {
      toast(`3D-Aufnahme: ${err.message}`, "warning");
    }
  });
})();

// --- 7: ai camera -------------------------------------------------------------------
(() => {
  const img = $("ki-img");
  let source = "/objekte/stream";
  const tabs = [...document.querySelectorAll("#ki-tabs .tab")];
  img.addEventListener("error", () => { if (img.getAttribute("src")) $("ki-empty").hidden = false; });
  img.addEventListener("load", () => { $("ki-empty").hidden = true; });
  function play() {
    $("ki-empty").hidden = true;
    img.src = `${source}?t=${Date.now()}`;
  }
  const status = poller(async () => {
    const s = await api("/objekte/status");
    const box = $("ki-objects");
    $("ki-ms").textContent = s.rechenzeit_ms != null ? `${Math.round(s.rechenzeit_ms)} ms` : "–";
    $("ki-count").textContent = s.anzahl != null ? s.anzahl : "–";
    if (!s.verfuegbar) {
      box.innerHTML = `<span class="obj">${s.fehler ? `KI nicht verfügbar: ${escapeHtml(s.fehler)}` : "KI nicht verfügbar"}</span>`;
      box.dataset.key = "";
      return;
    }
    const seen = new Map();
    for (const o of s.objekte || []) {
      const prev = seen.get(o.klasse);
      if (!prev) seen.set(o.klasse, { score: o.score, n: 1 });
      else { prev.n++; prev.score = Math.max(prev.score, o.score); }
    }
    const key = [...seen.keys()].sort().join("|");
    if (box.dataset.key === key) {
      // same objects: only refresh the numbers, no pop animation
      box.querySelectorAll(".obj").forEach((el) => {
        const v = seen.get(el.dataset.k);
        if (v) el.querySelector("i").textContent = `${Math.round(v.score * 100)} %`;
      });
      return;
    }
    box.dataset.key = key;
    box.innerHTML = [...seen.entries()]
      .map(([k, v]) => `<span class="obj" data-k="${escapeHtml(k)}">${v.n > 1 ? `${v.n}× ` : ""}${escapeHtml(k)}<i>${Math.round(v.score * 100)} %</i></span>`)
      .join("") || '<span class="obj">Gerade nichts im Bild</span>';
    if (hasGsap) gsap.fromTo(box.children, { scale: 0.6, opacity: 0 }, { scale: 1, opacity: 1, duration: 0.45, stagger: 0.05, ease: "back.out(2)" });
  }, 700);
  tabs.forEach((t) => t.addEventListener("click", () => {
    tabs.forEach((x) => x.classList.toggle("on", x === t));
    source = t.dataset.src;
    play();
  }));
  hooks.ki = {
    enter() { play(); status.start(); },
    leave() {
      // dropping the src ends the mjpeg stream, the pi stops encoding it
      img.removeAttribute("src");
      status.stop();
    },
  };
})();

// --- 8: interaction with skeleton overlay ------------------------------------------
(() => {
  const img = $("ia-img");
  const canvas = $("ia-skel");
  const surface = canvas2d(canvas);
  let people = [], skeleton = [];
  img.addEventListener("error", () => { if (img.getAttribute("src")) $("ia-empty").hidden = false; });
  img.addEventListener("load", () => { $("ia-empty").hidden = true; });
  const pose = poller(async () => {
    const ia = live.state && live.state.interaktion;
    if (!ia || !ia.aktiv) { people = []; return; }
    const d = await api("/interaktion/pose");
    people = d.personen || [];
    skeleton = d.skelett || skeleton;
  }, 180);

  function draw() {
    const { ctx, w, h } = surface();
    ctx.clearRect(0, 0, w, h);
    if (!people.length || !img.naturalWidth) return;
    // the image is letterboxed (object-fit: contain)
    const s = Math.min(w / img.naturalWidth, h / img.naturalHeight);
    const iw = img.naturalWidth * s, ih = img.naturalHeight * s;
    const ox = (w - iw) / 2, oy = (h - ih) / 2;
    const P = (p) => [ox + p[0] * iw, oy + p[1] * ih];
    for (const person of people) {
      const color = person.ziel ? C.bright : C.cyan;
      ctx.strokeStyle = color;
      ctx.lineWidth = 4;
      ctx.lineCap = "round";
      ctx.shadowColor = color;
      ctx.shadowBlur = 12;
      for (const [a, b] of skeleton) {
        const pa = person.kp[a], pb = person.kp[b];
        if (!pa || !pb || pa[2] < 0.3 || pb[2] < 0.3) continue;
        const [x1, y1] = P(pa), [x2, y2] = P(pb);
        ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
      }
      ctx.fillStyle = "#fff";
      for (const p of person.kp) {
        if (p[2] < 0.3) continue;
        const [x, y] = P(p);
        ctx.beginPath(); ctx.arc(x, y, 4, 0, Math.PI * 2); ctx.fill();
      }
      ctx.shadowBlur = 0;
    }
  }

  let lastMode = null;
  function updateState() {
    const ia = (live.state && live.state.interaktion) || {};
    const mode = ia.aktiv ? ia.modus : null;
    document.querySelectorAll("#gestures .gesture").forEach((g) => g.classList.toggle("on", g.dataset.mode === mode));
    if (mode !== lastMode && hasGsap) {
      const on = document.querySelector(`#gestures .gesture[data-mode="${mode}"]`);
      if (on) gsap.fromTo(on, { scale: 0.85 }, { scale: 1, duration: 0.7, ease: "elastic.out(1, 0.4)" });
    }
    lastMode = mode;
    const names = { bereit: "wartet auf ein Handzeichen", folgen: "folgt", herkommen: "kommt her", weggehen: "weicht zurück", sucht: "sucht die Person" };
    $("ia-status").textContent = !ia.aktiv ? "Interaktion aus" : ia.text || `Interaktion an · ${names[mode] || mode || "startet"}`;
  }

  hooks.interaktion = {
    enter() {
      $("ia-empty").hidden = true;
      img.src = `/camera/personen/stream?t=${Date.now()}`;
      pose.start();
    },
    leave() {
      img.removeAttribute("src");
      pose.stop();
      people = [];
    },
    frame: draw,
    state: updateState,
  };
})();

// --- 9: voice: transcript and a breathing sound ring -------------------------------
(() => {
  let lastHeard = null, lastSaid = null, t = 0, energy = 0;
  const surface = canvas2d($("mic-wave"));
  function pop(el) {
    const bubble = el.closest(".bubble");
    if (hasGsap) gsap.fromTo(bubble, { y: 16, scale: 0.97, opacity: 0.4 }, { y: 0, scale: 1, opacity: 1, duration: 0.6, ease: "back.out(1.8)" });
  }
  function updateState() {
    const sp = (live.state && live.state.sprache) || {};
    const st = (live.state && live.state.stimme) || {};
    const mic = $("mic");
    mic.classList.toggle("live", !!sp.verfuegbar);
    mic.classList.toggle("awake", !!sp.geweckt);
    if (sp.gehoert && sp.gehoert !== lastHeard) {
      lastHeard = sp.gehoert;
      // highlight the wake word
      $("vo-heard").innerHTML = `„${escapeHtml(sp.gehoert).replace(/\b(robi|robbie|ruby|robin)\b/gi, '<span class="wake">$&</span>')}“`;
      pop($("vo-heard"));
    } else if (!lastHeard) {
      $("vo-heard").textContent = sp.verfuegbar ? "Sag „Robi …“" : sp.pause ? `Mikrofon pausiert: ${sp.pause}` : "Mikrofon nicht verfügbar";
    }
    const cmd = $("vo-cmd");
    cmd.hidden = !sp.befehl;
    if (sp.befehl) cmd.textContent = `→ Befehl: ${sp.befehl}`;
    if (st.text && st.text !== lastSaid) {
      lastSaid = st.text;
      $("vo-said").textContent = `„${st.text}“`;
      pop($("vo-said"));
    }
    $("vo-said").closest(".bubble").classList.toggle("speaking", !!st.spricht);
  }
  function draw(dt) {
    const { ctx, w, h } = surface();
    ctx.clearRect(0, 0, w, h);
    t += dt;
    const sp = (live.state && live.state.sprache) || {};
    const st = (live.state && live.state.stimme) || {};
    const target = st.spricht ? 1 : sp.geweckt ? 0.7 : sp.verfuegbar ? 0.25 : 0.08;
    energy += (target - energy) * Math.min(1, dt * 4);
    const cx = w / 2, cy = h / 2, r0 = 72;
    const bars = 72;
    for (let i = 0; i < bars; i++) {
      const a = (i / bars) * Math.PI * 2 - Math.PI / 2;
      const wave = Math.sin(t * 5 + i * 0.7) * 0.5 + Math.sin(t * 3.1 - i * 1.3) * 0.5;
      const len = 8 + energy * (30 + 40 * Math.abs(wave));
      ctx.strokeStyle = st.spricht ? `rgba(0,255,185,${0.5 + 0.5 * Math.abs(wave)})` : `rgba(0,193,182,${0.35 + 0.4 * energy})`;
      ctx.lineWidth = 3;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * r0, cy + Math.sin(a) * r0);
      ctx.lineTo(cx + Math.cos(a) * (r0 + len), cy + Math.sin(a) * (r0 + len));
      ctx.stroke();
    }
  }
  hooks.sprache = { state: updateState, enter: updateState, frame: draw };
  $("say-form").addEventListener("submit", (e) => {
    e.preventDefault();
    const text = $("say-text").value.trim();
    if (text && send({ type: "say", text })) $("say-text").value = "";
  });
})();

// --- 10: healthbot ------------------------------------------------------------------
(() => {
  const order = ["anfahrt", "gesamtbild", "ansprechen", "anstupsen", "nachfrage", "hilfe"];
  const alias = { hilfe_suchen: "hilfe", hinfuehren: "hilfe" };
  let lastIdx = -1, alarmShown = false;
  const status = poller(async () => {
    const s = await api("/healthbot/status");
    const checks = s.checks || [];
    $("hb-checks").innerHTML = checks.map((c) => {
      const cls = c.zustand === "ok" ? "gut" : c.zustand === "auffaellig" ? "schlecht" : "";
      return `<div class="check"><span class="light ${cls}"></span><div><b>${escapeHtml(c.titel || c.name)}</b><span>${escapeHtml(c.text || "noch nicht geprüft")}</span></div></div>`;
    }).join("");
    const v = s.urteil;
    const verdict = $("hb-verdict");
    verdict.hidden = !v;
    if (v) {
      verdict.textContent = v.text || v.stufe;
      verdict.style.borderColor = v.stufe === "notfall" ? "var(--red)" : v.stufe === "unbekannt" ? "var(--line)" : "var(--bright)";
    }
    if (s.alarm && v) $("hb-alarm-text").textContent = v.text;
  }, 1000);

  function updateState() {
    const hb = (live.state && live.state.healthbot) || {};
    const z = alias[hb.zustand] || hb.zustand;
    const idx = order.indexOf(z);
    const finished = ["ansprechbar", "unauffaellig"].includes(hb.zustand);
    const items = document.querySelectorAll("#hb-steps li");
    items.forEach((li, i) => {
      li.classList.toggle("now", i === idx);
      li.classList.toggle("done", (idx >= 0 && i < idx) || (finished && i < 5));
    });
    if (idx !== lastIdx && idx >= 0 && hasGsap) gsap.fromTo(items[idx], { x: -16 }, { x: 0, duration: 0.6, ease: "back.out(2)" });
    lastIdx = idx;
    $("hb-status").textContent = hb.aktiv ? `Läuft · ${hb.schritt || hb.zustand}` : hb.schritt || (hb.zustand && hb.zustand !== "bereit" ? hb.zustand : "Bereit");
    const alarm = !!hb.alarm;
    $("hb-alarm").hidden = !alarm;
    if (alarm && !alarmShown && hasGsap) gsap.fromTo("#hb-alarm div", { scale: 2.2, opacity: 0 }, { scale: 1, opacity: 1, duration: 0.7, ease: "expo.out" });
    alarmShown = alarm;
  }

  hooks.healthbot = {
    enter() { status.start(); updateState(); },
    leave() { status.stop(); },
    state: updateState,
  };
  $("hb-sim").addEventListener("click", async () => {
    try {
      await api("/healthbot/simulation", { json: { szene: "liegt" } });
      toast("Simulierte Person liegt vor Robi", "info");
    } catch (err) {
      toast(`Simulation: ${err.message}`, "warning");
    }
  });
})();

// --- 11: telegram --------------------------------------------------------------------
(() => {
  $("tg-send").addEventListener("click", async (e) => {
    const button = e.currentTarget;
    button.disabled = true;
    const time = new Date().toLocaleTimeString("de-DE", { hour: "2-digit", minute: "2-digit" });
    const text = `Grüße aus der Präsentation! Robi ist live dabei (${time} Uhr).`;
    $("tg-status").textContent = "Sende …";
    $("tg-status").classList.remove("warn");
    try {
      await api("/telegram/send", { json: { text, markdown: false } });
      const msg = document.createElement("div");
      msg.className = "msg new";
      msg.innerHTML = `${escapeHtml(text)}<time>${time}</time>`;
      const chat = $("tg-chat");
      chat.append(msg);
      if (hasGsap) gsap.fromTo(msg, { y: 40, scale: 0.8, opacity: 0, transformOrigin: "0% 100%" }, { y: 0, scale: 1, opacity: 1, duration: 0.6, ease: "back.out(1.8)" });
      while (chat.children.length > 6) chat.firstElementChild.remove();
      $("tg-status").textContent = "Gesendet, schaut aufs Handy!";
    } catch (err) {
      $("tg-status").textContent = `Nicht gesendet: ${err.message}`;
      $("tg-status").classList.add("warn");
    } finally {
      button.disabled = false;
    }
  });
})();

// --- 12: thanks: robot with sparkles ------------------------------------------------
(() => {
  let stage = null, cloud = null, t = 0;
  const N = 260;
  const seeds = Array.from({ length: N }, () => [Math.random() * Math.PI * 2, 0.2 + Math.random() * 0.25, Math.random() * 0.4, 0.2 + Math.random() * 0.6]);
  hooks.danke = {
    enter() {
      if (!stage) {
        stage = robotStage("c-danke", { dist: 1.15, pitch: 0.32, yaw: -0.6, target: [0, 0, 0.27], autoRotate: 0.35, floorRadius: 0.55 });
        if (stage) cloud = stage.scene.createCloud({ size: 0.006, soft: 1, blend: true });
      }
    },
    frame(dt) {
      if (!stage) return;
      t += dt;
      const pos = new Float32Array(N * 3), col = new Float32Array(N * 4);
      seeds.forEach(([a, r, z, sp], i) => {
        const ang = a + t * sp;
        const zz = (z + t * 0.04 * sp) % 0.4;
        pos[i * 3] = Math.cos(ang) * r;
        pos[i * 3 + 1] = Math.sin(ang) * r;
        pos[i * 3 + 2] = zz;
        const fade = Math.sin((zz / 0.4) * Math.PI);
        col.set(i % 3 === 0 ? [0, 1, 0.73, fade] : [0, 0.76, 0.71, fade * 0.8], i * 4);
      });
      stage.scene.setCloud(cloud, pos, col);
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 7.5, tiltDegrees());
      stage.scene.render(dt);
    },
  };
})();

// --- state fan-out and animation loop ----------------------------------------------
function onState(s) {
  $("ro-vx").textContent = fmt(s.vx, 2);
  $("ro-vy").textContent = fmt(s.vy, 2);
  $("ro-om").textContent = Math.round(((s.omega || 0) * 180) / Math.PI);
  const c = s.collision || {};
  $("li-coll").textContent = c.enabled ? (c.blockiert ? "bremst!" : "an") : "aus";
  $("li-toggle").classList.toggle("on", !!c.enabled);
  for (const id of ["karte", "interaktion", "sprache", "healthbot"]) {
    if (hooks[id] && hooks[id].state) hooks[id].state();
  }
}

let lastFrame = performance.now();
function loop(now) {
  const dt = Math.min(0.05, (now - lastFrame) / 1000);
  lastFrame = now;
  // smooth the half second state updates so the wheels do not jump; while keys are held the command leads
  const s = live.state || {};
  const goal = drive.timer ? drive.command : { vx: Number(s.vx) || 0, vy: Number(s.vy) || 0, omega: Number(s.omega) || 0 };
  const k = Math.min(1, dt * 6);
  motion.vx += (goal.vx - motion.vx) * k;
  motion.vy += (goal.vy - motion.vy) * k;
  motion.omega += (goal.omega - motion.omega) * k;
  if (!document.hidden && slides[current]) {
    const hook = hooks[slides[current].dataset.id];
    if (hook && hook.frame) hook.frame(dt);
  }
  requestAnimationFrame(loop);
}

splitText();
buildDots();
driveHud();
// ?alle shows every step right away, handy for rehearsing
go(clamp(parseInt(location.hash.slice(1), 10) - 1 || 0, 0, slides.length - 1), params.has("alle"));
connect();
requestAnimationFrame(loop);
