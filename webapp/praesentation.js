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
  cyan: "#00e6dc", grey: "#d6d6de", grey2: "#a4a7bc", orange: "#ff9000", red: "#ff2640", yellow: "#ffd732",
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

// --- interstitials between slides -----------------------------------------------------
// the old slide fades out, then on the empty stage a short animation builds the next slide
// out of its own layout before the slide fades in on top. each slide picks a style that
// fits its topic with data-transition (lidar scan, assembly, traces, drive, grid, ...)
const scan = {
  active: false, style: null, rects: [], cast: [], edges: [], words: [], rings: [], pts: [], data: null,
  cx: 960, cy: 540, dir: 1, p: 0, lastP: 0, alpha: 0, text: 0, ui: 0, raf: 0, t0: 0,
};
const SCAN_RAY_DEG = 0.15;
const SCAN_HITS = 4;
const SCAN_MAX_EDGE_POINTS = 5000;
const SCAN_GLYPHS = "ABCDEFGHJKLMNOPQRSTUVWXYZ0123456789#%&<>/";
const MONO = "ui-monospace, Consolas, 'Courier New', monospace";
const STAGE_BOX = { x: 0, y: 0, w: 1920, h: 1080, kind: "Feld" };

function sweepOrigin(slide) {
  return (slide.dataset.sweep || "50% 50%").split(" ").map((v, i) => (parseFloat(v) / 100) * (i ? 1080 : 1920));
}

function stageRect(el) {
  const sb = $("stage").getBoundingClientRect();
  const r = el.getBoundingClientRect();
  return [(r.left - sb.left) / stageScale, (r.top - sb.top) / stageScale, r.width / stageScale, r.height / stageScale];
}

function kindOf(el) {
  if (el.matches("h1, h2")) return "Titel";
  if (el.matches("button, .btn, .kb, .mode, .seg")) return "Knopf";
  if (el.matches("canvas, img, svg, .frame, .phone")) return "Bild";
  if (el.matches("p, .lead, li, .kicker, .bubble")) return "Text";
  return "Feld";
}

// boxes of the visible content in stage pixels
function scanTargets(slide) {
  const out = [];
  const sel = "h1, h2, .kicker, .lead, p, li, .btn, button, .chip, .stat, .fact, .kb, .frame, .card, .part, .seg, .loc, .mode, .bubble, .phone, img, svg, .visual canvas";
  for (const el of slide.querySelectorAll(sel)) {
    const [x, y, w, h] = stageRect(el);
    if (w < 6 || h < 6 || x > 1920 || y > 1080 || x + w < 0 || y + h < 0) continue;
    out.push({ x, y, w, h, kind: kindOf(el) });
    if (out.length > 140) break;
  }
  return out;
}

// points along the outlines of the boxes
function scanEdges(rects) {
  const total = rects.reduce((sum, r) => sum + 2 * (r.w + r.h), 0);
  const spacing = Math.max(6, total / SCAN_MAX_EDGE_POINTS);
  const pts = [];
  for (const r of rects) {
    const per = 2 * (r.w + r.h);
    const n = Math.max(4, Math.round(per / spacing));
    for (let i = 0; i < n; i++) {
      let d = (i / n) * per, x, y;
      if (d < r.w) { x = r.x + d; y = r.y; }
      else if ((d -= r.w) < r.h) { x = r.x + r.w; y = r.y + d; }
      else if ((d -= r.h) < r.w) { x = r.x + r.w - d; y = r.y + r.h; }
      else { d -= r.w; x = r.x; y = r.y + r.h - d; }
      pts.push({ x, y, r: Math.random() });
    }
  }
  return pts;
}

// the heading of the next slide, word by word, for the decoding readout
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

// distances along a ray to the first few box edges: the boxes act like glass,
// so a scan shows more of the layout than a real lidar would
function scanCast(cx, cy, dx, dy, rects) {
  const hits = [];
  for (const { x, y, w, h } of rects) {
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

function castFan(cx, cy, a0, a1, step) {
  const now = performance.now();
  const n = Math.max(1, Math.ceil(Math.abs(a1 - a0) / step));
  for (let k = 0; k < n; k++) {
    const a = a0 + ((a1 - a0) * k) / n;
    const dx = Math.cos(a), dy = Math.sin(a);
    scanCast(cx, cy, dx, dy, scan.cast).forEach((t, i) => {
      scan.pts.push({ x: cx + dx * t, y: cy + dy * t, t0: now, near: i === 0 });
    });
  }
}

const ease3 = (k) => 1 - Math.pow(1 - k, 3);
const lerp = (a, b, k) => a + (b - a) * k;

// hit points of a scan: a white flash that cools down to green
function drawHits(ctx, now) {
  for (const pt of scan.pts) {
    const flash = Math.max(0, 1 - (now - pt.t0) / 250);
    const a = scan.alpha * (0.75 + 0.25 * flash);
    ctx.fillStyle = flash > 0.5 ? `rgba(225,255,248,${a})` : `rgba(0,255,185,${a})`;
    const r = (pt.near ? 2.2 : 1.6) + 2 * flash;
    ctx.fillRect(pt.x - r / 2, pt.y - r / 2, r, r);
  }
}

function drawReadout(ctx, x, y, first, second) {
  if (scan.ui < 0.01) return;
  x = clamp(x, 150, 1560);
  y = clamp(y, 120, 960);
  ctx.font = `600 17px ${MONO}`;
  ctx.fillStyle = `rgba(0,255,185,${0.9 * scan.ui})`;
  ctx.fillText(first, x, y);
  if (second) {
    ctx.fillStyle = `rgba(179,179,190,${0.8 * scan.ui})`;
    ctx.fillText(second, x, y + 24);
  }
}

function drawRangeRings(ctx, cx, cy, now) {
  if (scan.ui < 0.01) return;
  ctx.strokeStyle = `rgba(0,193,182,${0.16 * scan.ui})`;
  ctx.lineWidth = 1;
  for (let r = 150; r < 2000; r += 150) {
    ctx.beginPath();
    ctx.arc(cx, cy, r * (0.6 + 0.4 * scan.ui), 0, Math.PI * 2);
    ctx.stroke();
  }
  ctx.beginPath();
  ctx.moveTo(cx - 2000, cy); ctx.lineTo(cx + 2000, cy);
  ctx.moveTo(cx, cy - 2000); ctx.lineTo(cx, cy + 2000);
  ctx.stroke();
  // a tick ring that turns with the head
  const spin = (now / 1000) * 1.5 * scan.dir;
  ctx.strokeStyle = `rgba(0,255,185,${0.6 * scan.ui})`;
  ctx.lineWidth = 2;
  for (let k = 0; k < 48; k++) {
    const a = spin + (k / 48) * Math.PI * 2;
    const r0 = k % 4 ? 30 : 24;
    ctx.beginPath();
    ctx.moveTo(cx + Math.cos(a) * r0, cy + Math.sin(a) * r0);
    ctx.lineTo(cx + Math.cos(a) * 36, cy + Math.sin(a) * 36);
    ctx.stroke();
  }
  ctx.fillStyle = `rgba(255,255,255,${scan.ui})`;
  ctx.beginPath();
  ctx.arc(cx, cy, 6, 0, Math.PI * 2);
  ctx.fill();
}

function drawBeam(ctx, cx, cy, a, trailLength) {
  const trail = trailLength * scan.dir;
  const fan = ctx.createRadialGradient(cx, cy, 0, cx, cy, 1800);
  fan.addColorStop(0, "rgba(0,255,185,0.28)");
  fan.addColorStop(1, "rgba(0,255,185,0)");
  // the fan fades towards its tail in a few slices
  for (let k = 0; k < 6; k++) {
    ctx.globalAlpha = (1 - k / 6) * 0.55 * scan.alpha;
    const a0 = a - (trail * k) / 6, a1 = a - (trail * (k + 1)) / 6;
    ctx.fillStyle = fan;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.arc(cx, cy, 1800, Math.min(a0, a1), Math.max(a0, a1));
    ctx.closePath();
    ctx.fill();
  }
  ctx.globalAlpha = scan.alpha;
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
  ctx.globalAlpha = 1;
}

// --- the styles ---
const TRANSITIONS = {
  // the lidar turns once and its rays find the edges of the next slide
  lidar: {
    duration: 1.0,
    rings: true,
    draw(ctx, p, now) {
      const angle = (q) => -Math.PI / 2 + scan.dir * q * Math.PI * 2;
      if (p > scan.lastP) { castFan(scan.cx, scan.cy, angle(scan.lastP), angle(p), (SCAN_RAY_DEG * Math.PI) / 180); scan.lastP = p; }
      drawRangeRings(ctx, scan.cx, scan.cy, now);
      ctx.globalCompositeOperation = "lighter";
      if (p > 0 && p < 1) drawBeam(ctx, scan.cx, scan.cy, angle(p), 1.1);
      drawHits(ctx, now);
      ctx.globalCompositeOperation = "source-over";
      drawReadout(ctx, scan.cx + 52, scan.cy + 40, `LIDAR-SCAN  ${String(Math.round(p * 360)).padStart(3, " ")}°`, `${scan.pts.length.toLocaleString("de-DE")} Punkte`);
    },
  },

  // the parts fly in from all sides and click into place
  assemble: {
    duration: 1.1,
    rings: true,
    setup() {
      for (const pt of scan.edges) {
        const a = Math.random() * Math.PI * 2, d = 900 + Math.random() * 700;
        pt.sx = 960 + Math.cos(a) * d;
        pt.sy = 540 + Math.sin(a) * d;
        pt.delay = pt.r * 0.45;
      }
    },
    draw(ctx, p) {
      ctx.globalCompositeOperation = "lighter";
      let placed = 0;
      ctx.lineWidth = 1.5;
      for (const pt of scan.edges) {
        const k = clamp((p - pt.delay) / 0.55, 0, 1);
        if (k <= 0) continue;
        const e = ease3(k), eb = ease3(Math.max(0, k - 0.12));
        const x = lerp(pt.sx, pt.x, e), y = lerp(pt.sy, pt.y, e);
        if (k < 1) {
          ctx.strokeStyle = `rgba(0,255,185,${0.5 * scan.alpha})`;
          ctx.beginPath();
          ctx.moveTo(lerp(pt.sx, pt.x, eb), lerp(pt.sy, pt.y, eb));
          ctx.lineTo(x, y);
          ctx.stroke();
        } else placed++;
        ctx.fillStyle = k < 1 ? `rgba(225,255,248,${scan.alpha})` : `rgba(0,255,185,${0.8 * scan.alpha})`;
        ctx.fillRect(x - 1, y - 1, 2.2, 2.2);
      }
      ctx.globalCompositeOperation = "source-over";
      const share = scan.edges.length ? placed / scan.edges.length : 1;
      drawReadout(ctx, scan.cx + 30, scan.cy + 30, `AUFBAU  ${Math.round(share * 100)} %`, `${placed.toLocaleString("de-DE")} Teile`);
    },
  },

  // traces run from one node to every element, packets travel along them
  circuit: {
    duration: 1.2,
    rings: true,
    setup() {
      const rects = scan.rects.filter((r) => r.w < 1700).slice(0, 40);
      scan.data = rects.map((r, i) => {
        const tx = clamp(scan.cx, r.x + 12, r.x + r.w - 12);
        const ty = scan.cy < r.y ? r.y : scan.cy > r.y + r.h ? r.y + r.h : r.y + r.h / 2;
        // first along x, then along y, like a trace on a board
        const path = [[scan.cx, scan.cy], [tx, scan.cy], [tx, ty]];
        const len = Math.abs(tx - scan.cx) + Math.abs(ty - scan.cy);
        return { r, path, len, delay: (i / Math.max(1, rects.length)) * 0.45 };
      });
    },
    draw(ctx, p, now) {
      let done = 0;
      ctx.lineWidth = 1.5;
      for (const c of scan.data) {
        const k = clamp((p - c.delay) / 0.4, 0, 1);
        if (k <= 0) continue;
        const along = easeInOut(k) * c.len;
        const [p0, p1, p2] = c.path;
        const first = Math.abs(p1[0] - p0[0]);
        const head = along <= first
          ? [lerp(p0[0], p1[0], first ? along / first : 1), p0[1]]
          : [p1[0], lerp(p1[1], p2[1], (along - first) / Math.max(1, c.len - first))];
        ctx.strokeStyle = `rgba(0,193,182,${0.45 * scan.alpha})`;
        ctx.beginPath();
        ctx.moveTo(p0[0], p0[1]);
        if (along > first) { ctx.lineTo(p1[0], p1[1]); }
        ctx.lineTo(head[0], head[1]);
        ctx.stroke();
        // the element lights up once the trace has arrived
        if (k >= 1) {
          done++;
          const age = clamp((now - (c.arrived || (c.arrived = now))) / 350, 0, 1);
          const per = 2 * (c.r.w + c.r.h);
          ctx.strokeStyle = `rgba(0,255,185,${0.85 * scan.alpha})`;
          ctx.setLineDash([per * age, per]);
          ctx.strokeRect(c.r.x, c.r.y, c.r.w, c.r.h);
          ctx.setLineDash([]);
          ctx.fillStyle = `rgba(0,255,185,${scan.alpha})`;
          ctx.beginPath();
          ctx.arc(p2[0], p2[1], 3.5, 0, Math.PI * 2);
          ctx.fill();
        } else {
          ctx.globalCompositeOperation = "lighter";
          ctx.fillStyle = `rgba(225,255,248,${scan.alpha})`;
          ctx.shadowColor = C.bright;
          ctx.shadowBlur = 14;
          ctx.beginPath();
          ctx.arc(head[0], head[1], 4, 0, Math.PI * 2);
          ctx.fill();
          ctx.shadowBlur = 0;
          ctx.globalCompositeOperation = "source-over";
        }
      }
      ctx.fillStyle = `rgba(255,255,255,${scan.ui})`;
      ctx.fillRect(scan.cx - 7, scan.cy - 7, 14, 14);
      drawReadout(ctx, scan.cx + 30, scan.cy + 34, `VERBINDE  ${done}/${scan.data.length}`, "WebSocket /ws");
    },
  },

  // a small robi strafes across the stage and scans while it drives
  drive: {
    duration: 1.3,
    ease: "power1.inOut",
    setup() {
      const ltr = scan.dir > 0;
      const a = ltr ? [-120, 860] : [2040, 260], d = ltr ? [2040, 260] : [-120, 860];
      scan.data = { a, b: [ltr ? 700 : 1300, 980], c: [ltr ? 1200 : 700, 120], d, trail: [], spin: 0 };
    },
    draw(ctx, p, now) {
      const D = scan.data;
      const at = (t) => {
        const u = 1 - t;
        return [0, 1].map((i) => u * u * u * D.a[i] + 3 * u * u * t * D.b[i] + 3 * u * t * t * D.c[i] + t * t * t * D.d[i]);
      };
      const [x, y] = at(p);
      if (p > scan.lastP) {
        // the head turns fast while robi drives
        const s0 = D.spin, s1 = p * Math.PI * 16;
        castFan(x, y, s0, s1, 0.02);
        D.spin = s1;
        D.trail.push([x, y]);
        scan.lastP = p;
      }
      // wheel tracks: the body keeps facing forward, mecanum wheels drive it sideways
      ctx.strokeStyle = `rgba(0,193,182,${0.35 * scan.alpha})`;
      ctx.lineWidth = 2;
      for (const off of [-16, 16]) {
        ctx.beginPath();
        D.trail.forEach(([tx, ty], i) => (i ? ctx.lineTo(tx, ty + off) : ctx.moveTo(tx, ty + off)));
        ctx.stroke();
      }
      ctx.globalCompositeOperation = "lighter";
      drawHits(ctx, now);
      ctx.globalCompositeOperation = "source-over";
      if (p > 0 && p < 1) {
        ctx.save();
        ctx.translate(x, y);
        ctx.rotate(Math.sin(p * Math.PI * 2) * 0.08);
        ctx.fillStyle = "#33384f";
        ctx.strokeStyle = C.bright;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.roundRect(-34, -24, 68, 48, 8);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = "#15172b";
        for (const [wx, wy] of [[-24, -30], [12, -30], [-24, 22], [12, 22]]) ctx.fillRect(wx, wy, 14, 8);
        ctx.fillStyle = C.bright;
        ctx.fillRect(28, -12, 6, 24);
        ctx.fillStyle = "#fff";
        ctx.beginPath();
        ctx.arc(0, 0, 7, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
      drawReadout(ctx, x + 50, y + 44, `FAHRT  ${(p * 4.8).toFixed(1).replace(".", ",")} m`, "vy 0,40 m/s · seitwärts");
    },
  },

  // an occupancy grid fills in from robi's position, walls light up
  grid: {
    duration: 1.1,
    rings: true,
    setup() {
      const S = 20;
      const walls = new Set();
      for (const pt of scan.edges) walls.add(`${Math.floor(pt.x / S)},${Math.floor(pt.y / S)}`);
      const cells = [];
      for (let gy = 0; gy < 1080 / S; gy++) {
        for (let gx = 0; gx < 1920 / S; gx++) {
          const x = gx * S, y = gy * S;
          cells.push({ x, y, wall: walls.has(`${gx},${gy}`), d: Math.hypot(x + S / 2 - scan.cx, y + S / 2 - scan.cy) });
        }
      }
      scan.data = { S, cells, max: Math.max(...cells.map((c) => c.d)) };
    },
    draw(ctx, p) {
      const { S, cells, max } = scan.data;
      const front = p * (max + 120);
      let known = 0;
      for (const c of cells) {
        if (c.d > front) continue;
        known++;
        const edge = clamp(1 - (front - c.d) / 120, 0, 1);
        if (c.wall) ctx.fillStyle = `rgba(0,255,185,${(0.75 + 0.25 * edge) * scan.alpha})`;
        else ctx.fillStyle = `rgba(0,193,182,${(0.05 + 0.25 * edge) * scan.alpha})`;
        ctx.fillRect(c.x + 1, c.y + 1, S - 2, S - 2);
      }
      // robi's pose in the map
      if (scan.ui > 0.01) {
        ctx.save();
        ctx.translate(scan.cx, scan.cy);
        ctx.fillStyle = `rgba(255,255,255,${scan.ui})`;
        ctx.beginPath();
        ctx.moveTo(22, 0); ctx.lineTo(-12, -13); ctx.lineTo(-6, 0); ctx.lineTo(-12, 13);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      }
      drawReadout(ctx, scan.cx + 40, scan.cy + 40, `KARTE  ${Math.round((known / cells.length) * 100)} %`, "5 cm pro Zelle");
    },
  },

  // the layout tilts up out of the depth, with walls that sink into the plane
  depth: {
    duration: 1.2,
    ease: "power2.out",
    draw(ctx, p) {
      const e = p;
      const tilt = (1 - e) * 1.1, yaw = (1 - e) * 0.55 * scan.dir;
      const f = 1500, push = (1 - e) * 700, wall = (1 - e) * 70;
      const ct = Math.cos(tilt), st = Math.sin(tilt), cyw = Math.cos(yaw), syw = Math.sin(yaw);
      const project = (x, y, z) => {
        let X = x - 960, Y = y - 540, Z = z;
        const X1 = X * cyw + Z * syw, Z1 = -X * syw + Z * cyw;
        const Y2 = Y * ct - Z1 * st, Z2 = Y * st + Z1 * ct;
        const s = f / (f + Z2 + push);
        return [960 + X1 * s, 540 + Y2 * s];
      };
      ctx.globalCompositeOperation = "lighter";
      ctx.lineWidth = 1.2;
      for (const pt of scan.edges) {
        const [bx, by] = project(pt.x, pt.y, 0);
        const shade = clamp(pt.y / 1080, 0, 1);
        const col = `${Math.round(lerp(0, 0, shade))},${Math.round(lerp(153, 255, shade))},${Math.round(lerp(153, 185, shade))}`;
        if (wall > 1) {
          const [tx, ty] = project(pt.x, pt.y, -wall);
          ctx.strokeStyle = `rgba(${col},${0.25 * scan.alpha})`;
          ctx.beginPath();
          ctx.moveTo(bx, by);
          ctx.lineTo(tx, ty);
          ctx.stroke();
          ctx.fillStyle = `rgba(${col},${0.9 * scan.alpha})`;
          ctx.fillRect(tx - 1, ty - 1, 2, 2);
        }
        ctx.fillStyle = `rgba(${col},${0.8 * scan.alpha})`;
        ctx.fillRect(bx - 1, by - 1, 2, 2);
      }
      ctx.globalCompositeOperation = "source-over";
      drawReadout(ctx, 150, 930, `TIEFE  ${Math.round(wall)} cm`, `${scan.edges.length.toLocaleString("de-DE")} Punkte · 3-cm-Würfel`);
    },
  },

  // a scan line runs down and puts labelled boxes on everything it recognises
  detect: {
    duration: 1.1,
    ease: "none",
    setup() {
      scan.data = scan.rects.filter((r) => r.w < 1700 && r.h < 950).slice(0, 36).map((r) => ({ r, conf: 0.86 + Math.random() * 0.13, seen: 0 }));
    },
    draw(ctx, p, now) {
      const line = p * 1180 - 50;
      const band = ctx.createLinearGradient(0, line - 90, 0, line);
      band.addColorStop(0, "rgba(0,255,185,0)");
      band.addColorStop(1, `rgba(0,255,185,${0.18 * scan.alpha})`);
      ctx.fillStyle = band;
      ctx.fillRect(0, line - 90, 1920, 90);
      ctx.fillStyle = `rgba(0,255,185,${0.9 * scan.alpha})`;
      ctx.fillRect(0, line, 1920, 2);
      let found = 0;
      for (const d of scan.data) {
        if (line < d.r.y) continue;
        if (!d.seen) d.seen = now;
        found++;
        const k = clamp((now - d.seen) / 260, 0, 1);
        const { x, y, w, h } = d.r;
        const col = d.r.kind === "Knopf" ? "255,144,0" : d.r.kind === "Bild" ? "0,230,220" : "0,255,185";
        const corner = Math.min(22, w / 3, h / 3) * ease3(k);
        ctx.strokeStyle = `rgba(${col},${scan.alpha})`;
        ctx.lineWidth = 2;
        ctx.beginPath();
        for (const [cx, cy, sx, sy] of [[x, y, 1, 1], [x + w, y, -1, 1], [x, y + h, 1, -1], [x + w, y + h, -1, -1]]) {
          ctx.moveTo(cx + sx * corner, cy);
          ctx.lineTo(cx, cy);
          ctx.lineTo(cx, cy + sy * corner);
        }
        ctx.stroke();
        ctx.fillStyle = `rgba(${col},${0.06 * scan.alpha})`;
        ctx.fillRect(x, y, w, h);
        if (k > 0.4 && w > 50) {
          const label = `${d.r.kind} ${d.conf.toFixed(2).replace(".", ",")}`;
          ctx.font = `600 13px ${MONO}`;
          const tw = ctx.measureText(label).width + 10;
          ctx.fillStyle = `rgba(${col},${0.85 * scan.alpha})`;
          ctx.fillRect(x, y - 18, tw, 17);
          ctx.fillStyle = `rgba(0,0,40,${scan.alpha})`;
          ctx.fillText(label, x + 5, y - 15);
        }
      }
      drawReadout(ctx, 150, 930, `ERKANNT  ${found} Objekte`, "Hailo-10H · 40 TOPS");
    },
  },

  // a sound wave runs across and turns into the layout
  wave: {
    duration: 1.2,
    ease: "none",
    draw(ctx, p, now) {
      const t = now / 1000;
      const amp = 120 * Math.sin(Math.min(1, p * 2.2) * Math.PI * 0.5) * (1 - 0.6 * p);
      const waveY = (x) => scan.cy + amp * Math.sin(x * 0.011 + t * 9) * Math.sin(x * 0.0023 + t * 2.3);
      // the wave line itself
      ctx.globalCompositeOperation = "lighter";
      ctx.strokeStyle = `rgba(0,255,185,${0.8 * (1 - p) * scan.alpha})`;
      ctx.lineWidth = 2.5;
      ctx.shadowColor = C.bright;
      ctx.shadowBlur = 16;
      ctx.beginPath();
      for (let x = 0; x <= 1920; x += 8) (x ? ctx.lineTo(x, waveY(x)) : ctx.moveTo(x, waveY(x)));
      ctx.stroke();
      ctx.shadowBlur = 0;
      // the points ride on the wave and peel off into place from left to right
      for (const pt of scan.edges) {
        const k = easeInOut(clamp(p * 1.7 - (pt.x / 1920) * 0.7, 0, 1));
        const x = pt.x, y = lerp(waveY(pt.x), pt.y, k);
        ctx.fillStyle = k < 1 ? `rgba(225,255,248,${0.7 * scan.alpha})` : `rgba(0,255,185,${0.8 * scan.alpha})`;
        ctx.fillRect(x - 1, y - 1, 2, 2);
      }
      ctx.globalCompositeOperation = "source-over";
      // level bars in the readout
      const bars = Array.from({ length: 10 }, (_, i) => (Math.abs(Math.sin(t * 7 + i * 1.7)) * amp > 30 ? "▮" : "▯")).join("");
      drawReadout(ctx, 150, 930, `HÖRT ZU  ${bars}`, "„Robi …“ · Vosk auf dem Pi");
    },
  },

  // an ecg line runs across, each beat reveals the layout behind it
  pulse: {
    duration: 1.3,
    ease: "none",
    draw(ctx, p) {
      const head = p * 2120 - 100;
      const base = scan.cy;
      const ecg = (x) => {
        const ph = ((x % 420) + 420) % 420;
        if (ph > 150 && ph < 175) return -18 * Math.sin(((ph - 150) / 25) * Math.PI);
        if (ph > 195 && ph < 205) return 30 * ((ph - 195) / 10);
        if (ph > 205 && ph < 218) return 30 - 250 * ((ph - 205) / 13);
        if (ph > 218 && ph < 232) return -220 + 280 * ((ph - 218) / 14);
        if (ph > 232 && ph < 240) return 60 - 60 * ((ph - 232) / 8);
        if (ph > 275 && ph < 320) return -26 * Math.sin(((ph - 275) / 45) * Math.PI);
        return 0;
      };
      // the revealed layout behind the head
      ctx.globalCompositeOperation = "lighter";
      for (const pt of scan.edges) {
        if (pt.x > head) continue;
        const fresh = clamp(1 - (head - pt.x) / 160, 0, 1);
        ctx.fillStyle = fresh > 0.6 ? `rgba(225,255,248,${scan.alpha})` : `rgba(0,255,185,${0.8 * scan.alpha})`;
        ctx.fillRect(pt.x - 1, pt.y - 1, 2 + fresh * 2, 2 + fresh * 2);
      }
      // the trace, fading behind the head like on a monitor
      ctx.lineWidth = 3;
      ctx.shadowColor = C.bright;
      ctx.shadowBlur = 14;
      const from = Math.max(0, head - 900);
      for (let x = from; x < head; x += 6) {
        const a = clamp(1 - (head - x) / 900, 0, 1);
        ctx.strokeStyle = `rgba(0,255,185,${a * scan.alpha})`;
        ctx.beginPath();
        ctx.moveTo(x, base + ecg(x));
        ctx.lineTo(x + 6, base + ecg(x + 6));
        ctx.stroke();
      }
      ctx.shadowBlur = 0;
      ctx.fillStyle = `rgba(255,255,255,${scan.alpha})`;
      ctx.beginPath();
      ctx.arc(head, base + ecg(head), 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.globalCompositeOperation = "source-over";
      const bpm = 70 + Math.round(4 * Math.sin(p * 9));
      drawReadout(ctx, head + 24, base + 60, `PULS  ${bpm} /min`, "Healthbot prüft");
    },
  },
};

function scanKick() {
  if (!scan.raf) scan.raf = requestAnimationFrame(scanFrame);
}

function scanFrame() {
  scan.raf = 0;
  const ctx = $("sweep-line").getContext("2d");
  ctx.clearRect(0, 0, 1920, 1080);
  const now = performance.now();
  scan.rings = scan.rings.filter((r) => now - r.t0 < r.life);
  ctx.textBaseline = "top";
  if (scan.style) scan.style.draw(ctx, scan.p, now);

  // echo rings
  ctx.globalCompositeOperation = "lighter";
  for (const ring of scan.rings) {
    const k = (now - ring.t0) / ring.life;
    ctx.strokeStyle = `rgba(0,255,185,${0.6 * (1 - k)})`;
    ctx.lineWidth = 1.5 + 8 * (1 - k);
    ctx.beginPath();
    ctx.arc(ring.x, ring.y, 20 + ease3(k) * ring.r, 0, Math.PI * 2);
    ctx.stroke();
  }
  ctx.globalCompositeOperation = "source-over";

  // the heading of the next slide decodes word by word where it will stand
  const since = (now - scan.t0) / 1000;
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

  if (scan.active || scan.rings.length) scanKick();
  else ctx.clearRect(0, 0, 1920, 1080);
}

let scanTimeline = null;
function interstitial(previous, slide, forward) {
  if (scanTimeline) scanTimeline.kill();
  const style = TRANSITIONS[slide.dataset.transition] || TRANSITIONS.lidar;
  [scan.cx, scan.cy] = sweepOrigin(slide);
  scan.style = style;
  scan.dir = forward ? 1 : -1;
  scan.pts = [];
  scan.p = 0;
  scan.lastP = 0;
  scan.alpha = 1;
  scan.text = 1;
  scan.ui = 0;
  scan.data = null;
  scan.rects = scanTargets(slide);
  scan.cast = [...scan.rects, STAGE_BOX];
  scan.edges = scanEdges(scan.rects);
  scan.words = scanWords(slide);
  if (style.setup) style.setup();
  scan.active = true;
  scan.t0 = performance.now() + 250;
  gsap.set(slide, { opacity: 0 });
  const run = style.duration * (forward ? 1 : 0.85);
  const tl = gsap.timeline({ onComplete: () => { scan.active = false; scanTimeline = null; } });
  scanTimeline = tl;
  tl.to(previous, { opacity: 0, scale: 0.98, duration: 0.25, ease: "power1.in", transformOrigin: "50% 50%" }, 0)
    .add(() => {
      previous.classList.remove("leaving");
      gsap.set(previous, { clearProps: "opacity,transform" });
      if (style.rings) scan.rings.push({ x: scan.cx, y: scan.cy, t0: performance.now(), life: 600, r: 160 });
    }, 0.25)
    .to(scan, { ui: 1, duration: 0.35, ease: "power2.out" }, 0.2)
    .to(scan, { p: 1, duration: run, ease: style.ease || "power1.inOut" }, 0.25)
    .add(() => {
      if (style.rings) scan.rings.push({ x: scan.cx, y: scan.cy, t0: performance.now(), life: 900, r: 2000 });
    }, 0.25 + run)
    // the slide forms on top of its outline, then the effect goes
    .to(slide, { opacity: 1, duration: 0.5, ease: "power2.out" }, 0.25 + run - 0.1)
    .to(scan, { text: 0, duration: 0.25, ease: "power1.out" }, 0.25 + run - 0.1)
    .to(scan, { alpha: 0, ui: 0, duration: 0.6, ease: "power2.in" }, 0.25 + run);
  scanKick();
  return 0.25 + run - 0.05;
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
    delay = interstitial(previous, slide, forward);
    // the dot grid drifts a little per slide, which gives depth
    gsap.to(".bg-dots", { backgroundPosition: `${-index * 46}px ${index * 12}px`, duration: 1.6, ease: "sine.inOut" });
  } else if (previous) {
    previous.classList.remove("leaving");
  }
  introduce(slide, delay, scanned);
  director.slideChanged();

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

// --- operator mode: quiet keyboard overrides when a live demo fails -----------------
// a tap on ^ (the key left of 1) arms it; armed, only a dot and the last result show,
// the key list appears while ^ is held. one table per slide feeds both the key list
// and the dispatch, so the list never lies
const director = (() => {
  const SPOT_KEY = "presenter-spot";
  const HOLD_MS = 350;
  const TILT_STEP_DEG = 5;
  let armed = false, prompt = null, pressed = 0, peekTimer = 0;

  function note(text) {
    // the operator reads the outcome in the panel, the audience sees no toast
    $("op-slide").textContent = text;
    clearTimeout(note.timer);
    note.timer = setTimeout(() => { $("op-slide").textContent = ""; }, 3500);
  }

  function peek(on, ms = 0) {
    clearTimeout(peekTimer);
    $("op").classList.toggle("open", on);
    if (on && ms) peekTimer = setTimeout(() => $("op").classList.remove("open"), ms);
  }

  function savedSpot() {
    try { return JSON.parse(localStorage.getItem(SPOT_KEY)); } catch { return null; }
  }

  function saveSpot() {
    const k = live.state && live.state.karte;
    if (!k || !k.pose) return "Keine Position bekannt, erst orten";
    const spot = { x: Math.round(k.pose.x * 100) / 100, y: Math.round(k.pose.y * 100) / 100, winkel: Math.round(k.pose.winkel || 0) };
    try { localStorage.setItem(SPOT_KEY, JSON.stringify(spot)); } catch { return "Speichern nicht möglich"; }
    return `Standort gemerkt: ${fmt(spot.x, 2)} / ${fmt(spot.y, 2)} m, ${spot.winkel}°`;
  }

  function useSpot() {
    const spot = savedSpot();
    if (!spot) return "Kein Standort gemerkt (Shift+O)";
    return send({ type: "map_pose", ...spot }, true) ? "Robi sucht sich am gemerkten Standort" : "Nicht verbunden";
  }

  function ask(kind) {
    prompt = kind;
    $("op-label").textContent = kind === "say" ? "Robi sagt (Enter)" : "Befehl wie gesprochen (Enter)";
    $("op-form").hidden = false;
    $("op-text").value = kind === "speech" ? "robi " : "";
    $("op-text").focus();
  }

  function closeAsk() {
    prompt = null;
    $("op-form").hidden = true;
    $("op-text").blur();
  }

  const quiet = (m) => send(m, true);
  const hb = (a) => () => hooks.healthbot.control(a);
  const ia = (m) => () => hooks.interaktion.control(m);

  // [label, code, shift, text, run]; run returns what the panel shows afterwards
  const GLOBAL = [
    ["O", "KeyO", false, "Standort setzen (gemerkt)", useSpot],
    ["⇧O", "KeyO", true, "aktuellen Standort merken", saveSpot],
    ["T", "KeyT", false, "Robi etwas sagen lassen", () => { ask("say"); }],
    ["B", "KeyB", false, "Befehl wie gesprochen", () => { ask("speech"); }],
    ["M", "KeyM", false, "Robi verstummt", () => quiet({ type: "say_stop" }) && "Ruhe"],
    ["H", "KeyH", false, "zurück zum Start fahren", () => quiet({ type: "home" }) && "Fährt zum Start"],
    ["X", "KeyX", false, "alles leise abbrechen", () => {
      driveRelease();
      ["stop", "health_stop", "goto_cancel", "say_stop"].forEach((type) => quiet({ type }));
      return "Alles abgebrochen";
    }],
  ];
  const PER_SLIDE = {
    sturz: [
      ["U", "KeyU", false, "Sturz-Wache an / aus", () => hooks.sturz.arm()],
      ["R", "KeyR", false, "Raum = wo Robi gerade steht", () => { hooks.sturz.roomHere().then(note); return "Setze Raum …"; }],
      ["7", "Digit7", false, "Test-Sturz auslösen", () => { hooks.sturz.testFall().then(note); return "Löse aus …"; }],
      ["8", "Digit8", false, "STURZ-Anzeige (ohne Fahrt)", () => hooks.sturz.showAlarm()],
    ],
    healthbot: [
      ["G", "KeyG", false, "Check hier starten", hb("start")],
      ["J", "KeyJ", false, "Person antwortet „Ja“", () => quiet({ type: "speech", text: "ja" }) && "Antwort „ja“ gesendet"],
      ["L", "KeyL", false, "Person simulieren (Mock)", () => { hooks.healthbot.simulate(); return "Simulation"; }],
      ["1–6", null, false, "Schritt anzeigen", null],
      [". ,", null, false, "Schritt vor / zurück", null],
      ["R", "KeyR", false, "Satz des Schritts sprechen", hb("say")],
      ["7", "Digit7", false, "NOTFALL-Alarm an/aus", hb("alarm")],
      ["8", "Digit8", false, "Ergebnis „ansprechbar“", hb("ok")],
      ["0", "Digit0", false, "zurück zur Live-Anzeige", hb("live")],
      ["K", "KeyK", false, "Karte ⇄ Kamera tauschen", hb("swap")],
      ["⇧K", "KeyK", true, "Karte ganz aus / an", hb("map")],
      ["C", "KeyC", false, "Hauptkamera ⇄ Pose-Kamera", hb("camera")],
      ...[0, 1, 2, 3, 4, 5].map((i) => [null, `Digit${i + 1}`, false, null, hb(i)]),
      [null, "Period", false, null, hb("next")],
      [null, "Comma", false, null, hb("prev")],
    ],
    interaktion: [
      ["1", "Digit1", false, "Interaktion an", () => quiet({ type: "interaction_start" }) && "Interaktion an"],
      ["2", "Digit2", false, "Folge mir", () => quiet({ type: "follow" }) && "Folgt"],
      ["3 4", null, false, "Folgen pausieren / weiter", null],
      [null, "Digit3", false, null, () => quiet({ type: "follow_pause" }) && "Pause"],
      [null, "Digit4", false, null, () => quiet({ type: "follow_resume" }) && "Weiter"],
      ["0", "Digit0", false, "Interaktion aus", () => quiet({ type: "interaction_stop" }) && "Interaktion aus"],
      ["+ −", null, false, "Kamera neigen", null],
      [null, "+", false, null, () => quiet({ type: "camera_tilt", schritt: TILT_STEP_DEG }) && "Kamera hoch"],
      [null, "-", false, null, () => quiet({ type: "camera_tilt", schritt: -TILT_STEP_DEG }) && "Kamera runter"],
      ["⇧1–3", null, true, "Geste anzeigen", null],
      ...["folgen", "bereit", "weggehen"].map((m, i) => [null, `Digit${i + 1}`, true, null, ia(m)]),
      ["⇧0", "Digit0", true, "Live-Anzeige", ia("live")],
    ],
  };

  function slideId() {
    return slides[current] ? slides[current].dataset.id : "";
  }

  function entries() {
    return [...(PER_SLIDE[slideId()] || []), ...GLOBAL];
  }

  function renderKeys() {
    if (!armed) return;
    const own = PER_SLIDE[slideId()] || [];
    const row = ([label, , , text], sep) => `<div${sep ? ' class="sep"' : ""}><kbd>${label}</kbd><span>${text}</span></div>`;
    const ownRows = own.filter((e) => e[0]).map((e) => row(e));
    const globalRows = GLOBAL.map((e, i) => row(e, i === 0 && ownRows.length));
    $("op-keys").innerHTML = ownRows.join("") + globalRows.join("") + '<div class="sep"><kbd>^</kbd><span>tippen: Regie aus · halten: Liste</span></div>';
  }

  function show() {
    $("op").hidden = !armed;
    if (!armed) { closeAsk(); peek(false); }
    renderKeys();
  }

  // returns true when the key was the operator's
  function key(e) {
    if (e.code === "Backquote") {
      e.preventDefault();
      if (e.repeat) return true;
      pressed = performance.now();
      if (!armed) {
        armed = true;
        pressed = 0;  // arming tap, so its keyup must not disarm again
        show();
        peek(true, 4000);
      } else {
        peek(true);
      }
      return true;
    }
    if (!armed || e.ctrlKey || e.altKey || e.metaKey) return false;
    const hit = entries().find(([, code, shift, , run]) => run && (code === e.code || code === e.key) && (code === e.key || shift === e.shiftKey));
    if (!hit) return false;
    e.preventDefault();
    if (e.repeat) return true;
    const result = hit[4]();
    if (typeof result === "string") note(result);
    return true;
  }

  $("op-form").addEventListener("submit", (e) => {
    e.preventDefault();
    const text = $("op-text").value.trim();
    const kind = prompt;
    closeAsk();
    if (!text || (kind === "speech" && text.toLowerCase() === "robi")) return;
    if (kind === "say") note(quiet({ type: "say", text, vorrang: true }) ? `Robi sagt: ${text}` : "Nicht verbunden");
    else note(quiet({ type: "speech", text }) ? `Gehört: ${text}` : "Nicht verbunden");
  });
  $("op-text").addEventListener("keydown", (e) => {
    // ^ closes the field again; esc keeps its job as the emergency stop
    if (e.code === "Backquote") { e.preventDefault(); e.stopPropagation(); closeAsk(); }
  });
  $("op-text").addEventListener("blur", () => setTimeout(() => { if (document.activeElement !== $("op-text")) closeAsk(); }, 0));

  function keyUp(e) {
    if (e.code !== "Backquote" || !armed || !pressed) return;
    const short = performance.now() - pressed < HOLD_MS;
    pressed = 0;
    if (short) { armed = false; show(); } else peek(false);
  }

  return { key, keyUp, slideChanged: renderKeys };
})();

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
  if (typing) return;
  if (director.key(e)) return;
  if (e.ctrlKey || e.altKey || e.metaKey) return;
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
  director.keyUp(e);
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
  let stage = null, demoTilt = false, clock = 0;
  const HOME = { dist: 0.78, target: [0, 0, 0.17] };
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
      // the part in focus moves: camera tilts, sound waves at speaker and microphone
      const effect = n > 0 && n < items.length ? items[n - 1].dataset.effect : null;
      demoTilt = effect === "tilt";
      if (stage) {
        stage.robot.setEffect("speaker", effect === "speaker");
        stage.robot.setEffect("mic", effect === "mic");
      }
    },
    frame(dt) {
      if (!stage) return;
      clock += dt;
      // the camera step shows the whole range of the servo, -30 to +60 degrees
      const tilt = demoTilt ? 15 + 45 * Math.sin(clock * 1.4) : tiltDegrees();
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 7.5, tilt);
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
        // grows with the speed but levels off, so shift does not push it out of the frame
        const len = 0.16 + 0.2 * Math.tanh(speed / 0.3);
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
const mapShared = {};  // the healthbot minimap decodes the map the same way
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

  mapShared.build = buildMap;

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
  // tracking tab: boxes with the track number over the person camera;
  // the pose net only runs while the interaction is on
  const trackSurface = canvas2d($("ki-track"));
  let tracking = false, people = [];
  const pose = poller(async () => {
    const ia = live.state && live.state.interaktion;
    if (!ia || !ia.aktiv) { people = []; return; }
    people = (await api("/interaktion/pose")).personen || [];
  }, 200);
  function drawTracks() {
    const { ctx, w, h } = trackSurface();
    ctx.clearRect(0, 0, w, h);
    const ia = (live.state && live.state.interaktion) || {};
    $("ki-track-hint").textContent = !ia.aktiv ? "Tracking ist aus: Robi sieht nur das Bild"
      : people.length ? `${people.length} ${people.length === 1 ? "Person" : "Personen"} im Bild, jede behält ihre Nummer`
      : "Tracking an: wartet auf eine Person";
    if (!tracking || !people.length || !img.naturalWidth) return;
    // the image is letterboxed (object-fit: contain)
    const s = Math.min(w / img.naturalWidth, h / img.naturalHeight);
    const iw = img.naturalWidth * s, ih = img.naturalHeight * s;
    const ox = (w - iw) / 2, oy = (h - ih) / 2;
    ctx.font = `600 18px ${FONT}`;
    ctx.lineWidth = 3;
    for (const p of people) {
      if (!p.box) continue;
      const x = ox + p.box[0] * iw, y = oy + p.box[1] * ih;
      const bw = (p.box[2] - p.box[0]) * iw, bh = (p.box[3] - p.box[1]) * ih;
      const color = p.ziel ? C.bright : C.cyan;
      ctx.strokeStyle = color;
      ctx.shadowColor = color;
      ctx.shadowBlur = 10;
      ctx.strokeRect(x, y, bw, bh);
      ctx.shadowBlur = 0;
      const label = `${p.id != null ? `Person ${p.id}` : "Person"}${p.ziel ? " · folgt" : ""}`;
      const tw = ctx.measureText(label).width + 14;
      ctx.fillStyle = color;
      ctx.fillRect(x - 1.5, y - 28, tw, 28);
      ctx.fillStyle = "#000028";
      ctx.fillText(label, x + 6, y - 8);
    }
  }
  function setTracking(on) {
    tracking = on;
    $("ki-track-demo").hidden = !on;
    if (on) pose.start(); else { pose.stop(); people = []; }
  }
  tabs.forEach((t) => t.addEventListener("click", () => {
    tabs.forEach((x) => x.classList.toggle("on", x === t));
    source = t.dataset.src;
    setTracking("track" in t.dataset);
    play();
  }));
  hooks.ki = {
    enter() {
      play();
      status.start();
      const on = tabs.find((t) => t.classList.contains("on"));
      setTracking(!!on && "track" in on.dataset);
    },
    leave() {
      // dropping the src ends the mjpeg stream, the pi stops encoding it
      img.removeAttribute("src");
      status.stop();
      setTracking(false);
    },
    frame: drawTracks,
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
  let shownMode;  // set by the operator, undefined = live
  function updateState() {
    const ia = (live.state && live.state.interaktion) || {};
    const mode = shownMode !== undefined ? shownMode : ia.aktiv ? ia.modus : null;
    document.querySelectorAll("#gestures .gesture").forEach((g) => g.classList.toggle("on", g.dataset.mode === mode));
    if (mode !== lastMode && hasGsap) {
      const on = document.querySelector(`#gestures .gesture[data-mode="${mode}"]`);
      if (on) gsap.fromTo(on, { scale: 0.85 }, { scale: 1, duration: 0.7, ease: "elastic.out(1, 0.4)" });
    }
    lastMode = mode;
    const names = { bereit: "wartet auf ein Handzeichen", folgen: "folgt", herkommen: "kommt her", weggehen: "weicht zurück", sucht: "sucht die Person" };
    $("ia-status").textContent = shownMode !== undefined ? `Interaktion an · ${names[mode]}`
      : !ia.aktiv ? "Interaktion aus" : ia.text || `Interaktion an · ${names[mode] || mode || "startet"}`;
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
    control(mode) {
      shownMode = mode === "live" ? undefined : mode;
      updateState();
      return shownMode ? `Anzeige: ${shownMode}` : "Gesten: Live-Anzeige";
    },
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
    // sized to the canvas: the ring shrank when the live feed was added
    const k = Math.min(w, h) / 340, cx = w / 2, cy = h / 2, r0 = 72 * k;
    const bars = 72;
    for (let i = 0; i < bars; i++) {
      const a = (i / bars) * Math.PI * 2 - Math.PI / 2;
      const wave = Math.sin(t * 5 + i * 0.7) * 0.5 + Math.sin(t * 3.1 - i * 1.3) * 0.5;
      const len = (8 + energy * (30 + 40 * Math.abs(wave))) * k;
      ctx.strokeStyle = st.spricht ? `rgba(0,255,185,${0.5 + 0.5 * Math.abs(wave)})` : `rgba(0,193,182,${0.35 + 0.4 * energy})`;
      ctx.lineWidth = 3;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * r0, cy + Math.sin(a) * r0);
      ctx.lineTo(cx + Math.cos(a) * (r0 + len), cy + Math.sin(a) * (r0 + len));
      ctx.stroke();
    }
  }
  // live microphone: what the recognizer hears, to show why it struggles
  const feedSurface = canvas2d($("mf-wave"));
  const COLUMNS = 160, BLOCK_S = 0.02;  // 3.2 s of sound, one column per 20 ms
  let peaks = [], socket = null, rate = null, pending = 0, pendingPeak = 0, shown = false, heardAt = 0;
  function openSound() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    try {
      socket = new WebSocket(`${proto}//${location.host}/sprache/ton`);
    } catch {
      socket = null;
      return;
    }
    socket.binaryType = "arraybuffer";
    socket.onmessage = (e) => {
      if (typeof e.data === "string") {
        try { rate = JSON.parse(e.data).rate; } catch { /* heartbeat only */ }
        return;
      }
      if (!rate) return;
      heardAt = performance.now();
      const pcm = new Int16Array(e.data);
      const block = Math.max(1, Math.round(rate * BLOCK_S));
      for (let i = 0; i < pcm.length; i++) {
        pendingPeak = Math.max(pendingPeak, Math.abs(pcm[i]) / 32768);
        if (++pending >= block) {
          peaks.push(pendingPeak);
          pending = 0;
          pendingPeak = 0;
        }
      }
      if (peaks.length > COLUMNS) peaks.splice(0, peaks.length - COLUMNS);
    };
    // reconnect while the slide is shown, e.g. after a usb dropout of the mic
    socket.onclose = () => { socket = null; if (shown) setTimeout(() => { if (shown && !socket) openSound(); }, 1500); };
  }
  let liveInfo = {};
  const listen = poller(async () => { liveInfo = await api("/sprache/live"); }, 250);
  function drawFeed() {
    const { ctx, w, h } = feedSurface();
    ctx.clearRect(0, 0, w, h);
    const mid = h / 2, step = w / COLUMNS;
    ctx.strokeStyle = "rgba(179,179,190,0.25)";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(0, mid); ctx.lineTo(w, mid); ctx.stroke();
    const offset = COLUMNS - peaks.length;
    for (let i = 0; i < peaks.length; i++) {
      const p = peaks[i];
      // square root so quiet speech is still visible next to loud noise
      const half = Math.max(1, Math.sqrt(p) * (mid - 4));
      ctx.fillStyle = p > 0.95 ? C.red : p > 0.5 ? C.orange : C.bright;
      ctx.fillRect((offset + i) * step, mid - half, Math.max(1, step - 1.5), half * 2);
    }
    const deaf = !!liveInfo.taub;
    const moving = Math.hypot(motion.vx, motion.vy) > 0.02 || Math.abs(motion.omega) > 0.05;
    $("mi-deaf").classList.toggle("on", deaf);
    $("mi-motor").classList.toggle("on", moving);
    const silent = performance.now() - heardAt > 2000;
    $("mf-state").textContent = !liveInfo.verfuegbar ? "Mikrofon nicht verfügbar"
      : deaf ? "taub, Robi spricht" : silent ? "kein Ton" : `Pegel ${Math.round((liveInfo.pegel || 0) * 100)} %`;
    $("mf-partial").textContent = liveInfo.teil ? `versteht gerade: „${liveInfo.teil}“` : "";
  }
  hooks.sprache = {
    state: updateState,
    enter() {
      updateState();
      shown = true;
      peaks = [];
      if (!socket) openSound();
      listen.start();
    },
    leave() {
      shown = false;
      listen.stop();
      if (socket) socket.close();
      socket = null;
    },
    frame(dt) { draw(dt); drawFeed(); },
  };
  $("say-form").addEventListener("submit", (e) => {
    e.preventDefault();
    const text = $("say-text").value.trim();
    if (text && send({ type: "say", text })) $("say-text").value = "";
  });
})();

// --- 10: fall detection over wifi: curve, activity, room camera ------------------
// the detector is a second pi with its own server; robi polls it (health/fall_link.py)
// and the slide reads robi's /sturz/status, so it also works in the simulation
(() => {
  const ORDER = ["empty", "still", "walking", "movement", "sitting", "lying", "fall"];
  const ALARM_SHOW_S = 4;  // then the healthbot slide takes over while robi drives
  const HISTORY_S = 60;
  const DRIVING = "Healthbot fährt hin";  // reaction text from fall_link.py
  let status = null, onSlide = false, shownAlarm = null, alarmTimer = 0, camUrl;
  const surface = canvas2d($("fd-chart"));
  const statusPoll = poller(async () => {
    status = await api("/sturz/status");
    render();
  }, 500);

  $("fd-classes").innerHTML = ORDER.map((k) => `<div class="fd-class ${k}" data-k="${k}"><span></span><i><span></span></i><em></em></div>`).join("");

  function render() {
    if (!status) return;
    const s = status;
    $("fd-room").textContent = s.raum ? s.raum.name : "nicht festgelegt";
    const arm = $("fd-arm");
    arm.classList.toggle("on", !!s.aktiv);
    arm.textContent = s.aktiv ? "Sturz-Wache ist an" : "Sturz-Wache an";
    const line = $("fd-status");
    line.classList.toggle("warn", !s.verbunden);
    line.textContent = !s.url && !s.simulation ? "Keine Adresse der Sturzerkennung eingestellt"
      : !s.verbunden ? `Sturzerkennung ${s.fehler || "nicht verbunden"}`
      : s.warm === false ? "Sturzerkennung wärmt sich auf …"
      : `${s.simulation ? "Simulation" : "Live"} · erkennt gerade: ${s.aktivitaet_text || "–"}`;
    const conf = Number(s.konfidenz);
    const hot = s.konfidenz != null && Number.isFinite(conf) && conf >= (Number(s.schwelle) || 0.6);
    $("fd-conf").textContent = s.konfidenz != null && Number.isFinite(conf) ? `${Math.round(conf * 100)} %` : "–";
    $("fd-conf").classList.toggle("hot", hot || !!s.alarm);
    const labels = s.klassen_text || {};
    for (const row of $("fd-classes").children) {
      const k = row.dataset.k, p = Number((s.klassen || {})[k]) || 0;
      row.children[0].textContent = labels[k] || k;
      row.querySelector("i span").style.width = `${Math.round(p * 100)}%`;
      row.children[2].textContent = `${Math.round(p * 100)} %`;
      row.classList.toggle("now", k === s.aktivitaet);
    }
    showCamera(s.kamera_url);
    const last = (s.ereignisse || [])[0];
    if (s.alarm && last && last.id !== shownAlarm) {
      shownAlarm = last.id;
      alarm(last);
    }
  }

  function showCamera(url) {
    if (url === camUrl) return;
    camUrl = url;
    const img = $("fd-img");
    $("fd-empty").hidden = !!url;
    $("fd-empty").textContent = status && status.simulation ? "Raumkamera gibt es nur mit der echten Sturzerkennung" : "Keine Raumkamera";
    img.hidden = !url;
    if (url) img.src = url; else img.removeAttribute("src");
  }
  $("fd-img").addEventListener("error", () => {
    if (!camUrl) return;
    $("fd-img").hidden = true;
    $("fd-empty").hidden = false;
    $("fd-empty").textContent = "Raumkamera nicht erreichbar";
  });

  function alarm(event) {
    const driving = event.reaktion === DRIVING;
    const room = status && status.raum ? status.raum.name : "Raum";
    $("fd-alarm-text").textContent = driving ? `${room}: Robi fährt hin und schaut nach.`
      : event.reaktion === "Wache aus" ? "Sturz-Wache ist aus, Robi bleibt stehen." : event.reaktion;
    const el = $("fd-alarm");
    el.hidden = false;
    if (hasGsap) gsap.fromTo("#fd-alarm div", { scale: 2.2, opacity: 0 }, { scale: 1, opacity: 1, duration: 0.7, ease: "expo.out" });
    clearTimeout(alarmTimer);
    alarmTimer = setTimeout(() => {
      el.hidden = true;
      // robi is on its way: the healthbot slide shows the drive and the check
      const next = slides.findIndex((sl) => sl.dataset.id === "healthbot");
      if (driving && onSlide && event.id !== "regie" && next >= 0) go(next);
    }, ALARM_SHOW_S * 1000);
  }

  function draw() {
    const { ctx, w, h } = surface();
    ctx.clearRect(0, 0, w, h);
    const pad = { l: 16, r: 16, t: 78, b: 16 };
    const gw = w - pad.l - pad.r, gh = h - pad.t - pad.b;
    const X = (t) => pad.l + gw * (1 + t / HISTORY_S), Y = (v) => pad.t + gh * (1 - clamp(v, 0, 1));
    const thr = status && status.schwelle != null && Number.isFinite(Number(status.schwelle)) ? Number(status.schwelle) : 0.6;
    ctx.strokeStyle = "rgba(255,38,64,0.7)";
    ctx.setLineDash([8, 6]);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(pad.l, Y(thr));
    ctx.lineTo(w - pad.r, Y(thr));
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "rgba(255,38,64,0.85)";
    ctx.font = `600 13px ${FONT}`;
    ctx.textAlign = "right";
    ctx.fillText(`Alarm ab ${Math.round(thr * 100)} %`, w - pad.r, Y(thr) - 6);
    const pts = (status && status.verlauf) || [];
    if (pts.length >= 2) drawCurve(ctx, pts, X, Y, pad, gh, thr);
    drawMarks(ctx, X, Y, pad, gh, w);
  }

  function drawCurve(ctx, pts, X, Y, pad, gh, thr) {
    const grad = ctx.createLinearGradient(0, pad.t, 0, pad.t + gh);
    grad.addColorStop(0, "rgba(255,38,64,0.35)");
    grad.addColorStop(clamp(1 - thr, 0, 1), "rgba(0,193,182,0.25)");
    grad.addColorStop(1, "rgba(0,193,182,0.02)");
    const path = () => {
      ctx.beginPath();
      pts.forEach(([t, v], i) => (i ? ctx.lineTo(X(t), Y(v)) : ctx.moveTo(X(t), Y(v))));
    };
    path();
    ctx.lineTo(X(pts[pts.length - 1][0]), pad.t + gh);
    ctx.lineTo(X(pts[0][0]), pad.t + gh);
    ctx.closePath();
    ctx.fillStyle = grad;
    ctx.fill();
    path();
    ctx.strokeStyle = C.bright;
    ctx.lineWidth = 2.5;
    ctx.shadowColor = C.bright;
    ctx.shadowBlur = 10;
    ctx.stroke();
    ctx.shadowBlur = 0;
  }

  // alarms of the detector as red lines: a fall triggered by hand over the
  // wifi team's detector does not raise the curve, it would not show otherwise
  function drawMarks(ctx, X, Y, pad, gh, w) {
    const marks = (status && status.alarm_marken) || [];
    ctx.font = `600 14px ${FONT}`;
    for (const [t, conf, test] of marks) {
      const x = X(t);
      if (x < pad.l) continue;
      ctx.strokeStyle = C.red;
      ctx.lineWidth = 2.5;
      ctx.shadowColor = C.red;
      ctx.shadowBlur = 12;
      ctx.beginPath(); ctx.moveTo(x, pad.t - 4); ctx.lineTo(x, pad.t + gh); ctx.stroke();
      ctx.shadowBlur = 0;
      if (conf != null) {
        ctx.fillStyle = C.red;
        ctx.beginPath(); ctx.arc(x, Y(conf), 6, 0, Math.PI * 2); ctx.fill();
      }
      const label = test ? "Sturz manuell ausgelöst" : "Sturz erkannt";
      // keep the label inside the chart near the right edge
      const right = x + ctx.measureText(label).width + 10 > w - 16;
      ctx.textAlign = right ? "right" : "left";
      ctx.fillStyle = "#fff";
      ctx.fillText(label, right ? x - 8 : x + 8, pad.t + 10);
    }
  }

  function arm(on) {
    const want = on === undefined ? !(status && status.aktiv) : on;
    if (want && status && !status.raum) {
      toast("Erst den überwachten Raum festlegen", "warning");
      return "Kein Raum festgelegt (R)";
    }
    return send({ type: "sturz_wache", an: want }, true) ? (want ? "Sturz-Wache an" : "Sturz-Wache aus") : "Nicht verbunden";
  }

  async function testFall() {
    try {
      await api("/sturz/test", { method: "POST" });
      return "Test-Sturz ausgelöst";
    } catch (err) {
      toast(`Test-Sturz: ${err.message}`, "warning");
      return `Test-Sturz: ${err.message}`;
    }
  }

  async function roomHere() {
    try {
      status = await api("/sturz/raum/hier", { json: {} });
      render();
      return `Raum gesetzt: ${status.raum.name} (${fmt(status.raum.x)} / ${fmt(status.raum.y)} m)`;
    } catch (err) {
      return `Raum: ${err.message}`;
    }
  }

  $("fd-arm").addEventListener("click", () => arm());

  // setup, set once before the talk; fields are filled from the server when opened
  $("fd-setup").addEventListener("toggle", () => {
    if (!$("fd-setup").open || !status) return;
    $("fd-url").value = status.url || "";
    $("fd-name").value = status.raum ? status.raum.name : "";
    $("fd-x").value = status.raum ? status.raum.x : "";
    $("fd-y").value = status.raum ? status.raum.y : "";
  });
  $("fd-here").addEventListener("click", async () => {
    try {
      status = await api("/sturz/raum/hier", { json: { name: $("fd-name").value.trim() } });
      $("fd-x").value = status.raum.x;
      $("fd-y").value = status.raum.y;
      render();
      toast(`Raum gesetzt: ${status.raum.name}`, "info");
    } catch (err) {
      toast(`Raum: ${err.message}`, "warning");
    }
  });
  $("fd-form").addEventListener("submit", async (e) => {
    e.preventDefault();
    const num = (id) => Number(String($(id).value).replace(",", "."));
    const hasPoint = $("fd-x").value !== "" && $("fd-y").value !== "";
    const json = { url: $("fd-url").value.trim() || null };
    if (hasPoint) json.raum = { name: $("fd-name").value.trim(), x: num("fd-x"), y: num("fd-y") };
    try {
      status = await api("/sturz/einstellungen", { json });
      render();
      toast("Sturzerkennung eingerichtet", "info");
    } catch (err) {
      toast(`Einrichten: ${err.message}`, "warning");
    }
  });

  hooks.sturz = {
    enter() { onSlide = true; camUrl = undefined; statusPoll.start(); },
    leave() {
      onSlide = false;
      statusPoll.stop();
      clearTimeout(alarmTimer);
      $("fd-alarm").hidden = true;
      $("fd-img").removeAttribute("src");
      camUrl = undefined;
    },
    frame: draw,
    arm,
    testFall,
    roomHere,
    // operator: show the big alarm without a real fall, robi stays put
    showAlarm() { alarm({ id: "regie", reaktion: DRIVING }); return "Sturz-Anzeige"; },
  };
})();

// --- 11: healthbot: steps, checks and the camera with the pose overlay ------------
(() => {
  const order = ["anfahrt", "gesamtbild", "ansprechen", "nachfrage", "hilfe"];
  const alias = { hilfe_suchen: "hilfe", hinfuehren: "hilfe" };
  // the big alarm covers the slide, so it goes again after a while; the verdict stays
  const ALARM_SHOW_S = 10;
  // in these states robi looks around for someone, the main camera shows that best
  const SEARCH_STATES = ["anfahrt", "hilfe", "hilfe_suchen"];
  const MINIMAP_MIN_SPAN_M = 5;
  const MAP_TILE_KEY = "presenter-hb-karte";
  const TRAIL_POINTS = 400;
  // what robi says in a step, for the operator to replay by key
  const LINES = [
    "Ich fahre jetzt zu der Person.",
    "Ich schaue mir die Person genau an.",
    "Hallo, hören Sie mich? Ist alles in Ordnung?",
    "Können Sie mir antworten? Sagen Sie einfach ja.",
    "Ich hole jetzt Hilfe. Bitte bleiben Sie ruhig liegen.",
  ];
  // the checks as the operator display shows them, step index from which each is red
  const PUPPET_CHECKS = [
    { titel: "Liegende Haltung", text: "liegt am Boden", ab: 2 },
    { titel: "Regungslosigkeit", text: "bewegt sich kaum", ab: 2 },
    { titel: "Keine Antwort", text: "keine Reaktion auf Ansprache", ab: 4 },
    { titel: "Lage am Boden", text: "liegt seit über einer Minute", ab: 4 },
  ];
  const img = $("hb-img");
  const surface = canvas2d($("hb-cv"));
  let lastIdx = -1, alarmShown = false, alarmTimer = 0;
  let status = null;     // last /healthbot/status
  let cv = null;         // last /zustand/status (people and keypoints)
  let shownCamera;
  let puppet = null;     // operator display: { idx, alarm, verdict } overrides the live state

  img.addEventListener("error", () => { if (img.getAttribute("src")) $("hb-empty").hidden = false; });
  img.addEventListener("load", () => { $("hb-empty").hidden = true; });

  function showChecks(checks) {
    $("hb-checks").innerHTML = checks.map((c) => {
      const cls = c.zustand === "ok" ? "gut" : c.zustand === "auffaellig" ? "schlecht" : "";
      return `<div class="check"><span class="light ${cls}"></span><div><b>${escapeHtml(c.titel || c.name)}</b><span>${escapeHtml(c.text || "noch nicht geprüft")}</span></div></div>`;
    }).join("");
  }

  function showVerdict(v) {
    const verdict = $("hb-verdict");
    verdict.hidden = !v;
    if (!v) return;
    verdict.textContent = v.text || v.stufe;
    verdict.style.borderColor = v.stufe === "notfall" ? "var(--red)" : v.stufe === "unbekannt" ? "var(--line)" : "var(--bright)";
  }

  // the keypoints belong to the pose camera; over another camera they would sit beside the person
  function poseCamera() {
    const fromCv = cv && cv.erkennung && cv.erkennung.pose && cv.erkennung.pose.kamera;
    return (status && status.kamera) || fromCv || null;
  }

  function showCamera() {
    const name = view().cam === "haupt" && mainCamera ? mainCamera : poseCamera();
    if (name === shownCamera && img.getAttribute("src")) return;
    shownCamera = name;
    img.src = name ? `/camera/${encodeURIComponent(name)}/stream?t=${Date.now()}` : `/camera/stream?t=${Date.now()}`;
  }

  const statusPoll = poller(async () => {
    status = await api("/healthbot/status");
    showCamera();
    if (puppet) return;
    showChecks(status.checks || []);
    showVerdict(status.urteil);
    if (status.alarm && status.urteil) $("hb-alarm-text").textContent = status.urteil.text;
  }, 700);
  // asking keeps the pose detection on while the slide is shown
  const cvPoll = poller(async () => {
    cv = await api("/zustand/status");
    showCamera();
  }, 400);

  function personLabel(p) {
    const lying = p.liegend && p.liegend.zustand === "auffaellig";
    const score = p.score != null ? ` ${fmt(p.score, 2)}` : "";
    return `${p.pruefung ? "Healthbot prüft" : "Person"}${score}${lying ? " · liegt" : ""}`;
  }

  function drawPerson(ctx, p, lines, P, minConf) {
    const lying = p.liegend && p.liegend.zustand === "auffaellig";
    const color = lying ? C.red : p.pruefung || p.verfolgt ? C.bright : C.cyan;
    if (p.box) {
      const [x1, y1] = P([p.box[0], p.box[1]]), [x2, y2] = P([p.box[2], p.box[3]]);
      ctx.strokeStyle = color;
      ctx.lineWidth = p.pruefung || p.verfolgt ? 3 : 2;
      ctx.setLineDash(p.pruefung || p.verfolgt ? [] : [8, 6]);
      ctx.strokeRect(x1, y1, x2 - x1, y2 - y1);
      ctx.setLineDash([]);
      const text = personLabel(p);
      ctx.font = "600 15px ui-monospace, Consolas, monospace";
      const tw = ctx.measureText(text).width + 12;
      ctx.fillStyle = color;
      ctx.fillRect(x1, Math.max(0, y1 - 22), tw, 22);
      ctx.fillStyle = "#00001e";
      ctx.fillText(text, x1 + 6, Math.max(16, y1 - 6));
    }
    const kp = p.kp || [];
    ctx.strokeStyle = color;
    ctx.lineWidth = 4;
    ctx.lineCap = "round";
    ctx.shadowColor = color;
    ctx.shadowBlur = 10;
    for (const [a, b] of lines) {
      const pa = kp[a], pb = kp[b];
      if (!pa || !pb || pa[2] < minConf || pb[2] < minConf) continue;
      const [ax, ay] = P(pa), [bx, by] = P(pb);
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
    }
    ctx.shadowBlur = 0;
    ctx.fillStyle = "#fff";
    for (const k of kp) {
      if (k[2] < minConf) continue;
      const [x, y] = P(k);
      ctx.beginPath(); ctx.arc(x, y, 4, 0, Math.PI * 2); ctx.fill();
    }
  }

  function draw() {
    const { ctx, w, h } = surface();
    ctx.clearRect(0, 0, w, h);
    const tag = $("hb-cv-tag");
    if (view().cam === "haupt" && mainCamera && mainCamera !== poseCamera()) {
      tag.textContent = "Hauptkamera";
      tag.classList.remove("alert");
      return;
    }
    const people = (cv && cv.personen) || [];
    const checking = status && status.aktiv && status.person;
    const lyingNow = people.some((p) => p.liegend && p.liegend.zustand === "auffaellig");
    const count = people.length + (checking && !people.length ? 1 : 0);
    tag.textContent = !cv ? "Pose-KI · startet" : count ? `Pose-KI · ${count} ${count === 1 ? "Person" : "Personen"}${lyingNow ? " · liegt" : ""}` : "Pose-KI · keine Person im Bild";
    tag.classList.toggle("alert", !!lyingNow);
    if (!img.naturalWidth || !cv) return;
    // the image is letterboxed (object-fit: contain)
    const s = Math.min(w / img.naturalWidth, h / img.naturalHeight);
    const iw = img.naturalWidth * s, ih = img.naturalHeight * s;
    const ox = (w - iw) / 2, oy = (h - ih) / 2;
    const P = (p) => [ox + p[0] * iw, oy + p[1] * ih];
    const lines = (cv && cv.skelett) || [];
    const minConf = (cv.zustand && cv.zustand.schwellen && cv.zustand.schwellen.POSE_KP_MIN_CONF) || 0.4;
    // during a check the tracked person is the judged one; it keeps its own liegend and score, drawn on top
    const sorted = [...people].sort((a, b) => Number(a.verfolgt) - Number(b.verfolgt));
    for (const p of sorted) drawPerson(ctx, checking && p.verfolgt ? { ...p, pruefung: true } : p, lines, P, minConf);
    // status.person carries only box and keypoints, so it is drawn only when the camera list has nobody
    if (checking && !people.length) drawPerson(ctx, { ...status.person, pruefung: true }, lines, P, minConf);
  }

  // --- minimap: what robi plans, from the same feed as the map slide
  const mapSurface = canvas2d($("hb-map"));
  const mapView = new MapView(1, 1);
  let onSlide = false, mapSocket = null, hbMap = null, mapInfo = null, mapFitted = false;
  let mainCamera = null;
  let manual = null;  // the operator's choice { big, cam, key }, until the phase changes
  let mapEnabled = localStorage.getItem(MAP_TILE_KEY) !== "aus";
  let placed = "";

  function openMap() {
    if (mapSocket) return;
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const socket = new WebSocket(`${proto}//${location.host}/api/mapping/ws`);
    mapSocket = socket;
    socket.onmessage = (ev) => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      if (msg.type === "map" && msg.data && mapShared.build) {
        const built = mapShared.build(msg.data);
        if (built) hbMap = built.map;
      } else if (msg.type === "ortung") {
        mapInfo = msg.data;
      }
    };
    socket.onclose = () => {
      if (mapSocket !== socket) return;
      mapSocket = null;
      setTimeout(() => { if (onSlide) openMap(); }, 2000);
    };
  }

  function closeMap() {
    const socket = mapSocket;
    mapSocket = null;
    if (socket) socket.close();
  }

  // the healthbot drives with its own planner; its route is under healthbot.fahrt
  function hbRoute() {
    const o = mapInfo || {};
    const own = o.healthbot && o.healthbot.fahrt;
    return own && own.aktiv ? own : o.fahrt || {};
  }

  // driving: the map; looking around: the main camera; checking: the pose camera with its overlay
  function autoView() {
    const hb = (live.state && live.state.healthbot) || {};
    const route = hbRoute();
    if (hb.aktiv && route.aktiv && hbMap) return { big: "karte", cam: "pose", key: "fahrt" };
    if (hb.aktiv && SEARCH_STATES.includes(hb.zustand)) return { big: "kamera", cam: "haupt", key: `sucht-${hb.zustand}` };
    return { big: "kamera", cam: "pose", key: hb.aktiv ? "prueft" : "ruhe" };
  }

  function view() {
    const auto = autoView();
    if (manual && manual.key !== auto.key) manual = null;
    const v = manual || auto;
    return hbMap && mapEnabled ? v : { ...v, big: "kamera" };
  }

  // the two layers move between the tiles; an img keeps its stream when moved
  function place(v) {
    const mapOn = !!hbMap && mapEnabled;
    const key = mapOn ? v.big : "nur-kamera";
    $("hb-mini").hidden = !mapOn;
    if (key === placed) return;
    placed = key;
    const cam = $("hb-camlayer"), map = $("hb-maplayer");
    const camBig = !mapOn || v.big !== "karte";
    $("hb-cam").prepend(camBig ? cam : map);
    $("hb-mini").prepend(camBig ? map : cam);
    if (hasGsap) gsap.fromTo([cam, map], { opacity: 0 }, { opacity: 1, duration: 0.45, ease: "power1.out" });
  }

  function toggleMap() {
    mapEnabled = !mapEnabled;
    try { localStorage.setItem(MAP_TILE_KEY, mapEnabled ? "an" : "aus"); } catch { /* only this session then */ }
    return mapEnabled ? "Karte an" : "Karte aus";
  }

  function swapView() {
    if (!hbMap) return "Keine Karte geladen";
    if (!mapEnabled) return "Karte ist aus (Shift+K)";
    const v = view();
    manual = { ...v, big: v.big === "karte" ? "kamera" : "karte", key: autoView().key };
    return manual.big === "karte" ? "Groß: Karte" : "Groß: Kamera";
  }

  function switchCamera() {
    const v = view();
    manual = { ...v, cam: v.cam === "haupt" ? "pose" : "haupt", key: autoView().key };
    return manual.cam === "haupt" ? "Hauptkamera" : "Pose-Kamera mit KI";
  }

  // a click on the small tile brings it to the front, its x switches the map off
  $("hb-mini").addEventListener("click", (e) => {
    if (e.target.closest("#hb-mini-off")) { e.stopPropagation(); toggleMap(); return; }
    swapView();
  });

  // with a map the check runs in the map frame: only then the helper search uses
  // points far from the person, and the minimap can show the check
  function startCheck(quiet) {
    const k = live.state && live.state.karte;
    if (k && k.pose && k.sicher) {
      const message = { type: "health_check", x: Math.round(k.pose.x * 100) / 100, y: Math.round(k.pose.y * 100) / 100, rahmen: "karte" };
      return send(message, quiet) ? "Check gestartet (mit Karte)" : "Nicht verbunden";
    }
    return send({ type: "health_check" }, quiet) ? "Check gestartet (ohne Karte)" : "Nicht verbunden";
  }
  $("hb-start").addEventListener("click", () => startCheck(false));

  function miniTarget(w, h) {
    const o = mapInfo || {};
    const hv = o.healthbot || {};
    const pose = (o.ortung && o.ortung.pose) || (live.state && live.state.karte && live.state.karte.pose) || null;
    const route = hbRoute();
    const pts = [];
    if (pose) pts.push([pose.x, pose.y]);
    if (hv.ziel) pts.push(hv.ziel);
    if (hv.opfer) pts.push(hv.opfer);
    for (const p of hv.suchpunkte || []) pts.push(p);
    if (route.aktiv && Array.isArray(route.ziel)) pts.push(route.ziel);
    const t = new MapView(w, h);
    if (!pts.length) {
      if (hbMap.known) t.fit(...hbMap.known, 0.9); else t.fitMap(hbMap);
      return t;
    }
    // frame what matters, but never closer than a few metres across
    const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
    const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2;
    const half = MINIMAP_MIN_SPAN_M / 2;
    t.fit(Math.min(...xs, cx - half), Math.min(...ys, cy - half), Math.max(...xs, cx + half), Math.max(...ys, cy + half), 0.8);
    return t;
  }

  function drawMini() {
    if (!hbMap || !mapEnabled) return;
    const { ctx, w, h } = mapSurface();
    if (!w || !h) return;
    ctx.clearRect(0, 0, w, h);
    mapView.width = w; mapView.height = h;
    // glide towards the framing instead of jumping with every pose update
    const t = miniTarget(w, h);
    const k = mapFitted ? 0.08 : 1;
    mapView.scale += (t.scale - mapView.scale) * k;
    mapView.mx += (t.mx - mapView.mx) * k;
    mapView.my += (t.my - mapView.my) * k;
    mapFitted = true;

    const o = mapInfo || {};
    const hv = o.healthbot || {};
    const route = hbRoute();
    const pose = (o.ortung && o.ortung.pose) || (live.state && live.state.karte && live.state.karte.pose) || null;
    const P = (p) => mapView.toCanvas(p[0], p[1]);
    const now = performance.now();
    const [left, top] = mapView.toCanvas(hbMap.x0, hbMap.y0 + hbMap.height * hbMap.resolution);
    const size = hbMap.resolution * mapView.scale;
    ctx.imageSmoothingEnabled = size * stageScale < 3;
    ctx.drawImage(hbMap.image, left, top, hbMap.width * size, hbMap.height * size);
    const big = w > 500;
    const r = big ? 1 : 0.6;

    // area of the check around the reported spot
    if (Array.isArray(hv.ziel)) {
      const [x, y] = P(hv.ziel);
      ctx.strokeStyle = "rgba(255,144,0,0.85)";
      ctx.lineWidth = 2;
      ctx.setLineDash([6, 5]);
      ctx.beginPath(); ctx.arc(x, y, Math.max(8, (hv.radius_m || 1) * mapView.scale), 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
    }
    // viewpoints around the spot, filled once reached
    for (const [px, py, done] of hv.blickpunkte || []) {
      const [x, y] = P([px, py]);
      ctx.fillStyle = done ? C.petrol : "rgba(255,255,255,0.55)";
      ctx.fillRect(x - 4 * r, y - 4 * r, 8 * r, 8 * r);
    }
    // where robi has driven
    const trail = (o.spur || []).slice(-TRAIL_POINTS);
    if (trail.length > 1) {
      ctx.strokeStyle = "rgba(0,230,220,0.45)";
      ctx.lineWidth = big ? 2 : 1.5;
      ctx.lineJoin = "round";
      ctx.beginPath();
      trail.forEach((p, i) => { const [x, y] = P(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
    }
    // the search path: from robi over the points still to come, numbered
    const sp = hv.suchpunkte || [];
    if (sp.length) {
      const from = hv.suchpunkt ?? 0;
      const ahead = sp.slice(from);
      ctx.strokeStyle = "rgba(255,255,255,0.6)";
      ctx.lineWidth = big ? 2 : 1.5;
      ctx.setLineDash([5 * r + 2, 7 * r + 2]);
      ctx.beginPath();
      if (pose) ctx.moveTo(...P([pose.x, pose.y]));
      ahead.forEach((p, i) => { const [x, y] = P(p); pose || i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.font = `600 ${big ? 15 : 11}px ${FONT}`;
      ctx.textAlign = "left";
      sp.forEach((p, i) => {
        const [x, y] = P(p);
        const now_ = i === hv.suchpunkt;
        ctx.strokeStyle = now_ ? C.bright : i < from ? "rgba(0,153,153,0.8)" : "rgba(220,220,230,0.85)";
        ctx.lineWidth = now_ ? 3 : 1.5;
        ctx.beginPath(); ctx.arc(x, y, 9 * r, 0, Math.PI * 2); ctx.stroke();
        ctx.fillStyle = now_ ? C.bright : "rgba(220,220,230,0.85)";
        ctx.fillText(String(i + 1), x + 11 * r, y - 9 * r);
      });
    }
    // planned route with flowing dashes
    if (route.aktiv && Array.isArray(route.weg) && route.weg.length > 1) {
      ctx.strokeStyle = C.bright;
      ctx.lineWidth = big ? 3 : 2;
      ctx.setLineDash([10 * r, 8 * r]);
      ctx.lineDashOffset = -now / 40;
      ctx.beginPath();
      route.weg.forEach((p, i) => { const [x, y] = P(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
      ctx.setLineDash([]);
    }
    // people the camera sees
    for (const p of hv.personen || []) {
      const [x, y] = P([p.x, p.y]);
      ctx.fillStyle = C.cyan;
      ctx.beginPath(); ctx.arc(x, y, 6 * r, 0, Math.PI * 2); ctx.fill();
    }
    // the person on the floor, pulsing with a label; the reported spot until it is found
    const victim = Array.isArray(hv.opfer) ? hv.opfer : Array.isArray(hv.ziel) ? hv.ziel : null;
    if (victim) {
      const [x, y] = P(victim);
      const pulse = (now / 900) % 1;
      ctx.strokeStyle = `rgba(255,38,64,${1 - pulse})`;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(x, y, (8 + pulse * 22) * r, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = C.red;
      ctx.beginPath(); ctx.arc(x, y, 7 * r, 0, Math.PI * 2); ctx.fill();
      const label = "Verletzte Person";
      ctx.font = `600 ${big ? 17 : 12}px ${FONT}`;
      const tw = ctx.measureText(label).width + (big ? 16 : 10);
      const th = big ? 26 : 18;
      const lx = clamp(x - tw / 2, 2, w - tw - 2), ly = Math.max(2, y - 14 * r - th - 4);
      ctx.fillStyle = "rgba(255,38,64,0.92)";
      ctx.fillRect(lx, ly, tw, th);
      ctx.fillStyle = "#fff";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, lx + tw / 2, ly + th / 2 + 1);
      ctx.textAlign = "left";
      ctx.textBaseline = "alphabetic";
    }
    if (pose) {
      const [x, y] = P([pose.x, pose.y]);
      drawRobotIcon(ctx, x, y, ((pose.winkel || 0) * Math.PI) / 180, clamp(0.32 * mapView.scale, 14, 30), C.bright);
    }

    const n = (hv.suchpunkte || []).length;
    $("hb-map-tag").textContent = route.aktiv && route.wartet ? `Karte · ${route.wartet}`
      : route.aktiv && route.rest_m ? `Karte · fährt, noch ${fmt(route.rest_m, 1)} m`
      : route.aktiv ? "Karte · plant den Weg"
      : n ? `Karte · Helfersuche ${(hv.suchpunkt ?? 0) + 1}/${n}`
      : hv.ziel ? "Karte · Prüfbereich" : "Karte";
  }

  function showSteps(idx, finished) {
    const items = document.querySelectorAll("#hb-steps li");
    items.forEach((li, i) => {
      li.classList.toggle("now", i === idx);
      li.classList.toggle("done", (idx >= 0 && i < idx) || (finished && i < 5));
    });
    if (idx !== lastIdx && idx >= 0 && hasGsap) gsap.fromTo(items[idx], { y: -10 }, { y: 0, duration: 0.6, ease: "back.out(2)" });
    lastIdx = idx;
  }

  function showAlarm(alarm, text) {
    const el = $("hb-alarm");
    if (text) $("hb-alarm-text").textContent = text;
    if (alarm && !alarmShown) {
      if (hasGsap) {
        gsap.killTweensOf(el);
        gsap.set(el, { clearProps: "opacity" });
        gsap.fromTo("#hb-alarm div", { scale: 2.2, opacity: 0 }, { scale: 1, opacity: 1, duration: 0.7, ease: "expo.out" });
      }
      el.hidden = false;
      clearTimeout(alarmTimer);
      alarmTimer = setTimeout(() => {
        if (!hasGsap) { el.hidden = true; return; }
        gsap.to(el, { opacity: 0, duration: 0.8, onComplete: () => { el.hidden = true; gsap.set(el, { clearProps: "opacity" }); } });
      }, ALARM_SHOW_S * 1000);
    } else if (!alarm) {
      clearTimeout(alarmTimer);
      el.hidden = true;
    }
    alarmShown = alarm;
  }

  function showPuppet() {
    const { idx, alarm, verdict } = puppet;
    showSteps(idx, verdict === "ok");
    showChecks(PUPPET_CHECKS.map((c) => ({
      titel: c.titel,
      zustand: verdict === "ok" ? "ok" : idx >= c.ab ? "auffaellig" : "unbekannt",
      text: verdict === "ok" ? "unauffällig" : idx >= c.ab ? c.text : "noch nicht geprüft",
    })));
    showVerdict(verdict === "ok" ? { stufe: "ok", text: "Person ist ansprechbar, alles in Ordnung" }
      : alarm ? { stufe: "notfall", text: "Keine Reaktion: Notfall, Hilfe wird geholt" } : null);
    showAlarm(alarm, "Eine Person reagiert nicht. Hilfe ist unterwegs.");
    $("hb-status").textContent = verdict === "ok" ? "Fertig · Person ansprechbar" : idx >= 0 ? `Läuft · ${LINES[idx].replace(/^Ich /, "").replace(/\.$/, "")}` : "Bereit";
  }

  function updateState() {
    if (puppet) return;
    const hb = (live.state && live.state.healthbot) || {};
    const idx = order.indexOf(alias[hb.zustand] || hb.zustand);
    showSteps(idx, ["ansprechbar", "unauffaellig"].includes(hb.zustand));
    $("hb-status").textContent = hb.aktiv ? `Läuft · ${hb.schritt || hb.zustand}` : hb.schritt || (hb.zustand && hb.zustand !== "bereit" ? hb.zustand : "Bereit");
    showAlarm(!!hb.alarm);
  }

  // operator control: the display follows the keys instead of the robot
  function control(action) {
    if (action === "swap") return swapView();
    if (action === "map") return toggleMap();
    if (action === "start") return startCheck(true);
    if (action === "camera") return switchCamera();
    if (action === "say") {
      if (!puppet || puppet.idx < 0) return "Erst einen Schritt wählen";
      send({ type: "say", text: LINES[puppet.idx], vorrang: true });
      return `Robi sagt: ${LINES[puppet.idx]}`;
    }
    const p = puppet || { idx: -1, alarm: false, verdict: null };
    if (action === "live") {
      puppet = null;
      lastIdx = -1;
      showAlarm(false);
      if (status) { showChecks(status.checks || []); showVerdict(status.urteil); }
      updateState();
      return "Healthbot: Live-Anzeige";
    }
    if (action === "next") p.idx = Math.min(order.length - 1, p.idx + 1);
    else if (action === "prev") p.idx = Math.max(-1, p.idx - 1);
    else if (typeof action === "number") p.idx = action;
    if (action === "alarm") { p.idx = order.length - 1; p.alarm = !p.alarm; p.verdict = null; }
    else if (action === "ok") { p.verdict = p.verdict === "ok" ? null : "ok"; p.alarm = false; }
    else { p.alarm = false; p.verdict = null; }
    puppet = p;
    showPuppet();
    return p.verdict === "ok" ? "Anzeige: ansprechbar" : p.alarm ? "Anzeige: NOTFALL" : `Anzeige: Schritt ${p.idx + 1}`;
  }

  hooks.healthbot = {
    enter() {
      $("hb-empty").hidden = true;
      onSlide = true;
      statusPoll.start();
      cvPoll.start();
      openMap();
      api("/cameras").then((d) => { mainCamera = d.standard || null; }).catch(() => {});
      if (puppet) showPuppet(); else updateState();
    },
    leave() {
      onSlide = false;
      closeMap();
      statusPoll.stop();
      cvPoll.stop();
      img.removeAttribute("src");
      shownCamera = undefined;
      cv = null;
    },
    frame() {
      const v = view();
      place(v);
      showCamera();
      draw();
      drawMini();
    },
    state: updateState,
    control,
  };
  $("hb-sim").addEventListener("click", simulatePerson);
  async function simulatePerson() {
    try {
      // scene names come from the server, they changed once already
      const scenes = (status && status.szenen) || [];
      const szene = scenes.includes("liegend_regungslos") ? "liegend_regungslos" : scenes[0] || "liegend_regungslos";
      await api("/healthbot/simulation", { json: { szene } });
      toast("Simulierte Person liegt vor Robi", "info");
    } catch (err) {
      toast(`Simulation: ${err.message}`, "warning");
    }
  }
  hooks.healthbot.simulate = simulatePerson;
})();

// --- 12: telegram --------------------------------------------------------------------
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
      // only the sent greetings go, the scripted chat stays
      const sent = chat.querySelectorAll(".msg.new");
      if (sent.length > 3) sent[0].remove();
      $("tg-status").textContent = "Gesendet, schaut aufs Handy!";
    } catch (err) {
      $("tg-status").textContent = `Nicht gesendet: ${err.message}`;
      $("tg-status").classList.add("warn");
    } finally {
      button.disabled = false;
    }
  });

  // the map from the emergency message, as Robi sends it: floor plan, green
  // start at the door, the way drawing itself to the red person
  const view = canvas2d($("tg-map"));
  const walls = [[0, 0, 8, 0], [8, 0, 8, 5], [8, 5, 0, 5], [0, 5, 0, 0], [3.2, 0, 3.2, 3.2], [5.6, 5, 5.6, 2.4], [5.6, 1.2, 5.6, 0]];
  const way = [[0.6, 4.4], [2.2, 4.2], [4.4, 3.8], [5.6, 1.8], [6.6, 1.4], [7.2, 0.9]];
  const robot = [6.4, 1.5];
  let progress = 0, mapShown = false, t = 0;

  function drawMap() {
    const { ctx, w, h } = view();
    const s = Math.min((w - 16) / 8, (h - 16) / 5);
    const ox = (w - 8 * s) / 2, oy = (h - 5 * s) / 2;
    const X = (x) => ox + x * s, Y = (y) => oy + y * s;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = "#fff";
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = "#1e1e1e";
    ctx.lineWidth = 3;
    ctx.lineCap = "round";
    for (const [x1, y1, x2, y2] of walls) { ctx.beginPath(); ctx.moveTo(X(x1), Y(y1)); ctx.lineTo(X(x2), Y(y2)); ctx.stroke(); }
    // the way, drawn up to the current progress
    const lens = way.slice(1).map((p, i) => Math.hypot(p[0] - way[i][0], p[1] - way[i][1]));
    let left = progress * lens.reduce((a, b) => a + b, 0);
    ctx.strokeStyle = "rgb(80,140,230)";
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(X(way[0][0]), Y(way[0][1]));
    for (let i = 1; i < way.length && left > 0; i++) {
      const k = Math.min(1, left / lens[i - 1]);
      left -= lens[i - 1];
      const a = way[i - 1], b = way[i];
      ctx.lineTo(X(a[0] + (b[0] - a[0]) * k), Y(a[1] + (b[1] - a[1]) * k));
    }
    ctx.stroke();
    const dot = (p, r, colour) => { ctx.fillStyle = colour; ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), r, 0, Math.PI * 2); ctx.fill(); };
    dot(way[0], 7, "rgb(40,170,70)");
    dot(robot, 7, "rgb(40,110,220)");
    // the person pulses so the eye finds it at once
    const pulse = 9 + Math.sin(t * 4) * 2;
    ctx.globalAlpha = 0.25;
    dot(way[way.length - 1], pulse + 6, "rgb(225,30,30)");
    ctx.globalAlpha = 1;
    dot(way[way.length - 1], 9, "rgb(225,30,30)");
  }

  hooks.telegram = {
    enter() { progress = 0; mapShown = false; },
    steps(n) {
      const now = n >= 3;
      if (now && !mapShown) progress = 0;
      mapShown = now;
      if (mapShown) drawMap();
    },
    frame(dt) {
      if (!mapShown) return;
      t += dt;
      progress = Math.min(1, progress + dt / 2.2);
      drawMap();
    },
  };
})();

// --- 13: thanks: robot with sparkles ------------------------------------------------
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
