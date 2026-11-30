// presenter page: slides with live data and demo buttons
//
// talks to the robot only through the public api (websocket /ws plus the http
// endpoints), so every drive command goes through the watchdog like in the
// app. live data is only polled while its slide is shown, the pi has enough
// to do

"use strict";

const $ = (id) => document.getElementById(id);
const fmt = (v, digits = 2) => Number(v || 0).toFixed(digits).replace(".", ",");
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

const live = { state: null, socket: null, connected: false, mock: false };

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
  setTimeout(() => {
    el.classList.add("out");
    setTimeout(() => el.remove(), 400);
  }, ms);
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
    } else if (msg.type === "alert" && msg.text) {
      toast(msg.text, msg.level || "info", msg.level === "emergency" ? 8000 : 4000);
    } else if (msg.type === "error" && msg.text) {
      toast(msg.text, "warning");
    }
  };
}

function send(message) {
  if (!live.socket || live.socket.readyState !== WebSocket.OPEN) {
    toast("Nicht mit Robi verbunden", "warning");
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
  el.classList.toggle("on", live.connected && !live.mock);
  el.classList.toggle("sim", live.connected && live.mock);
  el.classList.toggle("off", !live.connected);
  $("conn-text").textContent = !live.connected ? "getrennt – verbinde …" : live.mock ? "Simulation" : "Live · Robi";
  $("title-live").innerHTML = !live.connected
    ? "Verbinde mit Robi …"
    : live.mock
      ? "● Simulation läuft — alle Funktionen zum Ausprobieren"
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
    $("hw-akku").textContent = battery.text ? `${battery.text} — Spannung wird überwacht` : "Spannung wird überwacht";
    updateConnection();
  } catch {
    // diagnostics are optional, the slide works without them
  }
}

// --- slides and steps -------------------------------------------------------------
const slides = [...document.querySelectorAll(".slide")];
const hooks = {};
let current = -1;
let shownSteps = 0;

function stepsOf(slide) {
  return [...slide.querySelectorAll("[data-step]")];
}

function showSteps(n) {
  const steps = stepsOf(slides[current]);
  shownSteps = clamp(n, 0, steps.length);
  steps.forEach((s, i) => {
    s.classList.toggle("shown", i < shownSteps);
    s.classList.toggle("current", i === shownSteps - 1);
  });
  const hook = hooks[slides[current].dataset.id];
  if (hook && hook.steps) hook.steps(shownSteps);
}

function go(index, allSteps = false) {
  index = clamp(index, 0, slides.length - 1);
  if (index === current) return;
  const previous = slides[current];
  if (previous) {
    const hook = hooks[previous.dataset.id];
    if (hook && hook.leave) hook.leave();
  }
  current = index;
  slides.forEach((s, i) => {
    s.classList.toggle("on", i === index);
    s.classList.toggle("past", i < index);
  });
  const slide = slides[index];
  const hook = hooks[slide.dataset.id];
  if (hook && hook.enter) hook.enter();
  showSteps(allSteps ? stepsOf(slide).length : 0);
  [...$("dots").children].forEach((d, i) => {
    d.classList.toggle("on", i === index);
    d.classList.toggle("seen", i < index);
  });
  $("pager-n").textContent = index + 1;
  history.replaceState(null, "", `#${index + 1}`);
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
    b.title = title ? title.textContent : `Folie ${i + 1}`;
    b.addEventListener("click", () => go(i, true));
    dots.append(b);
  });
  $("pager-total").textContent = slides.length;
  document.querySelectorAll(".recap .chip").forEach((c, i) => c.style.setProperty("--i", i));
}

// --- input -------------------------------------------------------------------------
function emergencyStop() {
  const button = $("estop");
  button.classList.remove("hit");
  void button.offsetWidth;
  button.classList.add("hit");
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
  if (["ArrowRight", "PageDown", " ", "n"].includes(e.key)) {
    e.preventDefault();
    next();
  } else if (["ArrowLeft", "PageUp", "p"].includes(e.key)) {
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

function flash(button, e) {
  if (e) {
    const r = button.getBoundingClientRect();
    button.style.setProperty("--x", `${e.clientX - r.left}px`);
    button.style.setProperty("--y", `${e.clientY - r.top}px`);
  }
  button.classList.add("flash");
  requestAnimationFrame(() => requestAnimationFrame(() => button.classList.remove("flash")));
}

document.addEventListener("click", (e) => {
  const button = e.target.closest("button");
  if (!button) return;
  if (button.dataset.cmd) {
    flash(button, e);
    send(JSON.parse(button.dataset.cmd));
  } else if (button.dataset.say) {
    flash(button, e);
    send({ type: "say", text: button.dataset.say });
  }
  button.blur();
});

$("estop").addEventListener("click", emergencyStop);
$("fullscreen").addEventListener("click", toggleFullscreen);

// --- shared 3d robot stage ----------------------------------------------------------
const motion = { vx: 0, vy: 0, omega: 0 };

function robotStage(canvasId, opts = {}) {
  const canvas = $(canvasId);
  let scene;
  try {
    scene = new Robot3D.Scene3D(canvas, opts);
  } catch (err) {
    canvas.replaceWith(Object.assign(document.createElement("div"), {
      className: "frame-empty", textContent: "3D-Ansicht braucht WebGL",
    }));
    return null;
  }
  const robot = Robot3D.buildRobot(scene);
  scene.root.add(robot.node);
  const floor = Robot3D.addFloor(scene, opts.floorRadius || 0.45);
  return { scene, robot, floor };
}

function tiltDegrees() {
  const t = live.state && live.state.kamera_neigung;
  return t && t.winkel != null ? Number(t.winkel) : null;
}

// the lidar scan as a glowing miniature room on the floor around the robot (title slide)
function scanToCloud(points, radius = 0.2) {
  const pos = [], col = [];
  const sorted = points.map((p) => p[1]).filter((d) => d > 0.05 && d <= 8).sort((a, b) => a - b);
  if (!sorted.length) return { pos, col };
  // scale by the far end (98th percentile) so room corners stay inside the radius
  const scale = radius / Math.max(0.5, sorted[Math.floor((sorted.length - 1) * 0.98)]);
  for (const [deg, d] of points) {
    if (!(d > 0.05) || d > 8) continue;
    const a = (deg * Math.PI) / 180;
    pos.push(Math.cos(a) * d * scale, Math.sin(a) * d * scale, 0.004);
    const t = clamp((d - 0.3) / 3, 0, 1);
    col.push(0.3 + 0.7 * (1 - t), 0.55 + 0.3 * t, 1.0, 0.9);
  }
  return { pos, col };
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

// --- 0: title -------------------------------------------------------------------
(() => {
  let stage = null, cloud = null;
  const scan = poller(async () => {
    const d = await api("/lidar/scan");
    if (!stage || !d || !d.punkte) return;
    const { pos, col } = scanToCloud(d.punkte);
    stage.scene.setCloud(cloud, pos, col);
  }, 300);
  hooks.titel = {
    enter() {
      if (!stage) {
        stage = robotStage("c-titel", { dist: 1.2, pitch: 0.42, yaw: -0.9, target: [0, 0, -0.13], autoRotate: 0.22, floorRadius: 0.55 });
        if (stage) cloud = stage.scene.createCloud({ size: 0.012, soft: 1, blend: true });
      }
      scan.start();
      refreshBattery();
    },
    leave() {
      scan.stop();
    },
    frame(dt) {
      if (!stage) return;
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 5.5, tiltDegrees());
      stage.scene.render(dt);
    },
  };
})();

// --- 1: hardware with callouts -------------------------------------------------------
(() => {
  let stage = null;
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
  hooks.hardware = {
    enter() {
      if (!stage) stage = robotStage("c-hardware", { dist: 0.62, pitch: 0.42, yaw: -0.8, target: [0, 0, 0.1], autoRotate: 0.18 });
      refreshBattery();
    },
    steps(n) {
      shown = n;
      labels.forEach((l, i) => {
        // re-trigger the pop animation for a label that just appeared
        if (i < n && l.hidden) {
          l.hidden = false;
          l.style.animation = "none";
          void l.offsetWidth;
          l.style.animation = "";
        }
        if (i >= n) l.hidden = true;
      });
    },
    frame(dt) {
      if (!stage) return;
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 5.5, tiltDegrees());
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
        const lw = labels[i].offsetWidth || 140, lh = labels[i].offsetHeight || 30;
        const lx = left ? clamp(p.x - 90 - lw / 2, lw / 2 + 6, w / 2 - lw / 2) : clamp(p.x + 90 + lw / 2, w / 2 + lw / 2, w - lw / 2 - 6);
        placed.push({ i, p, left, lx, ly: p.y - 30, lh });
      });
      for (const side of [true, false]) {
        const col = placed.filter((c) => c.left === side).sort((a, b) => a.ly - b.ly);
        // push apart top-down, then pull back up if the column ran off the bottom
        for (let k = 1; k < col.length; k++) {
          const gap = (col[k - 1].lh + col[k].lh) / 2 + 10;
          col[k].ly = Math.max(col[k].ly, col[k - 1].ly + gap);
        }
        for (let k = col.length - 1; k >= 0; k--) {
          const limit = k === col.length - 1 ? h - col[k].lh / 2 - 6 : col[k + 1].ly - (col[k].lh + col[k + 1].lh) / 2 - 10;
          col[k].ly = Math.max(col[k].lh / 2 + 6, Math.min(col[k].ly, limit));
        }
      }
      let lines = "";
      for (const c of placed) {
        labels[c.i].style.left = `${c.lx}px`;
        labels[c.i].style.top = `${c.ly}px`;
        lines += `<line x1="${c.p.x}" y1="${c.p.y}" x2="${c.lx}" y2="${c.ly}"/><circle cx="${c.p.x}" cy="${c.p.y}" r="3.5"/>`;
      }
      svg.innerHTML = lines;
    },
  };
})();

// --- 2: architecture wires --------------------------------------------------------
(() => {
  const links = [
    ["app", "server"], ["pres", "server"], ["esp", "server"], ["tg", "server"],
    ["server", "nav"], ["server", "ki"], ["server", "voice"], ["server", "health"],
    ["nav", "guard"], ["health", "guard"], ["guard", "motors"],
    ["lidar", "nav"], ["cams", "ki"], ["mic", "voice"],
  ];
  function draw() {
    const svg = $("arch-wires");
    const box = svg.getBoundingClientRect();
    if (!box.width) return;
    svg.setAttribute("viewBox", `0 0 ${box.width} ${box.height}`);
    const center = (name) => {
      const el = document.querySelector(`[data-node="${name}"]`);
      const r = el.getBoundingClientRect();
      return { l: r.left - box.left, r: r.right - box.left, y: r.top - box.top + r.height / 2, x: r.left - box.left + r.width / 2 };
    };
    let paths = "";
    for (const [from, to] of links) {
      const a = center(from), b = center(to);
      const forward = b.x > a.x;
      const x1 = forward ? a.r : a.l, x2 = forward ? b.l : b.r;
      const mid = (x1 + x2) / 2;
      const d = `M${x1},${a.y} C${mid},${a.y} ${mid},${b.y} ${x2},${b.y}`;
      paths += `<path d="${d}"/><path class="flow" d="${d}"/>`;
    }
    svg.innerHTML = paths;
  }
  hooks.architektur = {
    enter() {
      // after the slide transition the boxes stand where they belong
      setTimeout(draw, 50);
      setTimeout(draw, 950);
    },
  };
  window.addEventListener("resize", () => {
    if (slides[current] && slides[current].dataset.id === "architektur") draw();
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
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 5.5, tiltDegrees());
      stage.scene.render(dt);
    },
  };
})();

// --- 4: lidar radar ---------------------------------------------------------------
(() => {
  const canvas = $("c-lidar");
  const ctx = canvas.getContext("2d");
  let scans = []; // last few scans for an afterglow
  let range = 3;
  let sweep = 0;
  let nearest = null;
  const scan = poller(async () => {
    const d = await api("/lidar/scan");
    if (!d || !Array.isArray(d.punkte)) return;
    const pts = d.punkte.filter((p) => p[1] > 0.05);
    scans.unshift(pts);
    scans = scans.slice(0, 4);
    $("li-points").textContent = pts.length;
    nearest = null;
    for (const p of pts) if (!nearest || p[1] < nearest[1]) nearest = p;
    $("li-near").textContent = nearest ? `${fmt(nearest[1], 2)} m` : "–";
    // zoom to the room: 90th percentile of the distances
    const sorted = pts.map((p) => p[1]).sort((a, b) => a - b);
    if (sorted.length) {
      const target = clamp(sorted[Math.floor(sorted.length * 0.9)] * 1.15, 1.5, 6);
      range += (target - range) * 0.2;
    }
    $("li-note").textContent = d.alter_s != null ? `Live vom Lidar · Scan ${fmt(d.alter_s, 2)} s alt` : "Live vom Lidar";
  }, 200);

  function draw(dt) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const cx = w / 2, cy = h / 2;
    const R = Math.min(w, h) * 0.46;
    const s = R / range;
    // dish
    const g = ctx.createRadialGradient(cx, cy, 0, cx, cy, R);
    g.addColorStop(0, "rgba(40,90,200,0.22)");
    g.addColorStop(1, "rgba(10,20,50,0.05)");
    ctx.fillStyle = g;
    ctx.beginPath(); ctx.arc(cx, cy, R, 0, Math.PI * 2); ctx.fill();
    // range rings every metre
    ctx.font = "12px Segoe UI, sans-serif";
    ctx.textAlign = "left";
    for (let m = 1; m <= Math.floor(range); m++) {
      ctx.strokeStyle = "rgba(120,170,255,0.18)";
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(cx, cy, m * s, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = "rgba(150,180,230,0.55)";
      ctx.fillText(`${m} m`, cx + 4, cy - m * s - 4);
    }
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      ctx.strokeStyle = "rgba(120,170,255,0.08)";
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(a) * R, cy + Math.sin(a) * R); ctx.stroke();
    }
    // sweep beam, one turn per lidar revolution looks frantic, so slower
    sweep += dt * 2.2;
    const beam = ctx.createConicGradient ? ctx.createConicGradient(sweep - 0.9, cx, cy) : null;
    if (beam) {
      beam.addColorStop(0, "rgba(45,226,196,0)");
      beam.addColorStop(0.14, "rgba(45,226,196,0.22)");
      beam.addColorStop(0.145, "rgba(45,226,196,0)");
      ctx.fillStyle = beam;
      ctx.beginPath(); ctx.arc(cx, cy, R, 0, Math.PI * 2); ctx.fill();
    }
    // points: front is up, left is left
    const toXY = (deg, d) => {
      const a = (deg * Math.PI) / 180;
      return [cx - Math.sin(a) * d * s, cy - Math.cos(a) * d * s];
    };
    ctx.globalCompositeOperation = "lighter";
    scans.forEach((pts, age) => {
      const alpha = [1, 0.4, 0.2, 0.1][age];
      for (const [deg, d] of pts) {
        if (d > range * 1.05) continue;
        const [x, y] = toXY(deg, d);
        const t = clamp(d / range, 0, 1);
        const r = Math.round(255 * (1 - t) + 60 * t), gg = Math.round(90 + 140 * t), b = Math.round(120 + 135 * t);
        ctx.fillStyle = `rgba(${r},${gg},${b},${alpha})`;
        ctx.beginPath(); ctx.arc(x, y, age ? 1.8 : 2.6, 0, Math.PI * 2); ctx.fill();
        if (!age) {
          ctx.fillStyle = `rgba(${r},${gg},${b},0.12)`;
          ctx.beginPath(); ctx.arc(x, y, 7, 0, Math.PI * 2); ctx.fill();
        }
      }
    });
    ctx.globalCompositeOperation = "source-over";
    // nearest obstacle
    if (nearest && nearest[1] <= range) {
      const [x, y] = toXY(nearest[0], nearest[1]);
      ctx.strokeStyle = "rgba(255,90,110,0.85)";
      ctx.setLineDash([4, 5]);
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(x, y); ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(x, y, 9 + Math.sin(performance.now() / 180) * 2, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = "#ffd0d6";
      ctx.font = "600 13px Segoe UI, sans-serif";
      ctx.fillText(`${fmt(nearest[1], 2)} m`, x + 12, y - 10);
    }
    // the robot, front up
    const fw = 0.3 * s, fl = 0.36 * s;
    ctx.fillStyle = "rgba(77,163,255,0.25)";
    ctx.strokeStyle = "#8cc4ff";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect ? ctx.roundRect(cx - fw / 2, cy - fl / 2, fw, fl, 4) : ctx.rect(cx - fw / 2, cy - fl / 2, fw, fl);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#fff";
    ctx.beginPath(); ctx.moveTo(cx, cy - fl / 2 - 8); ctx.lineTo(cx - 6, cy - fl / 2 + 2); ctx.lineTo(cx + 6, cy - fl / 2 + 2); ctx.fill();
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

// --- 5: map ---------------------------------------------------------------------------
(() => {
  const canvas = $("c-karte");
  const ctx = canvas.getContext("2d");
  const view = new MapView(1, 1);
  let socket = null, map = null, glow = null, info = null, fitted = false, ripples = [];

  // dark theme map: unknown transparent, free space faint blue, walls bright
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
          img.data[k] = 190; img.data[k + 1] = 230; img.data[k + 2] = 255; img.data[k + 3] = 255;
          wimg.data[k] = 80; wimg.data[k + 1] = 170; wimg.data[k + 2] = 255; wimg.data[k + 3] = 255;
        } else if (occ <= 19) {
          img.data[k] = 40; img.data[k + 1] = 70; img.data[k + 2] = 140; img.data[k + 3] = 120;
        } else {
          img.data[k] = 60; img.data[k + 1] = 80; img.data[k + 2] = 120; img.data[k + 3] = 70;
        }
      }
    }
    g.putImageData(img, 0, 0);
    wg.putImageData(wimg, 0, 0);
    const origin = (i.origin && i.origin.position) || { x: 0, y: 0 };
    const res = Number(i.resolution);
    const m = { image: c, width, height, resolution: res, x0: Number(origin.x), y0: Number(origin.y) };
    // world box of the known area, for a tight fit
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
          if (first) fitted = false;
        }
      } else if (msg.type === "ortung") {
        info = msg.data;
      }
    };
    socket.onclose = () => {
      if (socket && slides[current] && slides[current].dataset.id === "karte") setTimeout(() => { if (socket) open(); }, 2000);
    };
  }

  function draw() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); fitted = false; }
    view.width = w; view.height = h;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    if (!map) {
      ctx.fillStyle = "rgba(160,175,210,0.7)";
      ctx.font = "16px Segoe UI, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("Noch keine Karte — Robi muss erst einmal herumfahren.", w / 2, h / 2);
      return;
    }
    if (!fitted) {
      if (map.known) view.fit(...map.known, 0.88); else view.fitMap(map);
      fitted = true;
    }
    view.drawGrid(ctx, "rgba(120,150,255,0.07)");
    const [left, top] = view.toCanvas(map.x0, map.y0 + map.height * map.resolution);
    const size = map.resolution * view.scale;
    ctx.imageSmoothingEnabled = false;
    // glow behind the walls, then the crisp map
    ctx.save();
    ctx.filter = "blur(6px)";
    ctx.globalAlpha = 0.9;
    ctx.drawImage(glow, left, top, map.width * size, map.height * size);
    ctx.restore();
    ctx.drawImage(map.image, left, top, map.width * size, map.height * size);

    const o = info || {};
    const now = performance.now();
    // trail
    const trail = o.spur || [];
    if (trail.length > 1) {
      ctx.strokeStyle = "rgba(155,107,255,0.6)";
      ctx.lineWidth = 2.5;
      ctx.lineJoin = "round";
      ctx.beginPath();
      trail.forEach((p, i) => { const [x, y] = view.toCanvas(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
    }
    // planned route with flowing dashes
    const drive = o.fahrt || {};
    if (drive.aktiv && Array.isArray(drive.weg) && drive.weg.length > 1) {
      ctx.strokeStyle = "#2de2c4";
      ctx.lineWidth = 3;
      ctx.setLineDash([10, 8]);
      ctx.lineDashOffset = -now / 40;
      ctx.beginPath();
      drive.weg.forEach((p, i) => { const [x, y] = view.toCanvas(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
      ctx.setLineDash([]);
    }
    if (drive.aktiv && Array.isArray(drive.ziel)) {
      const [x, y] = view.toCanvas(drive.ziel[0], drive.ziel[1]);
      const pulse = (now / 900) % 1;
      ctx.strokeStyle = `rgba(45,226,196,${1 - pulse})`;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(x, y, 8 + pulse * 22, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = "#2de2c4";
      ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI * 2); ctx.fill();
    }
    // click ripples
    ripples = ripples.filter((r) => now - r.t < 900);
    for (const r of ripples) {
      const k = (now - r.t) / 900;
      ctx.strokeStyle = `rgba(255,255,255,${1 - k})`;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(r.x, r.y, 6 + k * 40, 0, Math.PI * 2); ctx.stroke();
    }
    // robot
    const pose = (o.ortung && o.ortung.pose) || (live.state && live.state.karte && live.state.karte.pose);
    if (pose) {
      const [x, y] = view.toCanvas(pose.x, pose.y);
      const a = -((pose.winkel || 0) * Math.PI) / 180;
      const halo = ctx.createRadialGradient(x, y, 0, x, y, 46);
      halo.addColorStop(0, "rgba(77,163,255,0.45)");
      halo.addColorStop(1, "rgba(77,163,255,0)");
      ctx.fillStyle = halo;
      ctx.beginPath(); ctx.arc(x, y, 46, 0, Math.PI * 2); ctx.fill();
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(a);
      ctx.fillStyle = "#fff";
      ctx.shadowColor = "#4da3ff";
      ctx.shadowBlur = 16;
      ctx.beginPath(); ctx.moveTo(14, 0); ctx.lineTo(-9, 9); ctx.lineTo(-5, 0); ctx.lineTo(-9, -9); ctx.closePath(); ctx.fill();
      ctx.restore();
    }
  }

  function updateStatus() {
    const k = live.state && live.state.karte;
    const el = $("map-status");
    if (!k) { el.textContent = "Keine Karte geladen"; return; }
    let text = k.text || "";
    const f = k.fahrt || {};
    if (f.aktiv) text += ` · fährt${f.rest_m != null ? `, noch ${fmt(f.rest_m, 1)} m` : ""}${f.wartet ? ` — ${f.wartet}` : ""}`;
    else if (f.grund) text += ` · letzte Fahrt: ${f.grund}`;
    el.textContent = text;
    el.classList.toggle("warn", !k.sicher);
  }

  canvas.addEventListener("click", (e) => {
    if (!map) return;
    const r = canvas.getBoundingClientRect();
    const cx = e.clientX - r.left, cy = e.clientY - r.top;
    const [x, y] = view.toWorld(cx, cy);
    ripples.push({ x: cx, y: cy, t: performance.now() });
    send({ type: "goto", x: Math.round(x * 100) / 100, y: Math.round(y * 100) / 100 });
  });

  hooks.karte = {
    enter() { if (!socket) open(); fitted = false; },
    leave() {
      // the mapping page counts as a watcher of goal drives; close it so it does not linger
      const s = socket;
      socket = null;
      if (s) s.close();
    },
    frame() { draw(); },
    state: updateStatus,
  };
})();

// --- 6: 3d room -----------------------------------------------------------------------
(() => {
  let stage = null, cloud = null, data = null, realColors = true, status = null, refresh = null, robotNode = null;

  function heightColor(z) {
    const t = clamp(z / 1.8, 0, 1);
    // blue floor to violet to warm top
    return [0.2 + 0.8 * t, 0.45 + 0.25 * Math.sin(t * Math.PI), 1.0 - 0.6 * t];
  }

  function apply() {
    if (!stage || !data) return;
    const n = data.pos.length / 3;
    const col = new Float32Array(n * 4);
    for (let i = 0; i < n; i++) {
      const c = realColors && data.rgb[i * 4 + 3] ? data.rgb.subarray(i * 4, i * 4 + 3) : heightColor(data.pos[i * 3 + 2]);
      col[i * 4] = c[0]; col[i * 4 + 1] = c[1]; col[i * 4 + 2] = c[2]; col[i * 4 + 3] = data.alpha ? data.alpha[i] : 1;
    }
    stage.scene.setCloud(cloud, data.pos, col);
    cloud.size = data.voxel * 1.5;
  }

  function frameCamera() {
    const p = data.pos;
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (let i = 0; i < p.length; i += 3) {
      x0 = Math.min(x0, p[i]); x1 = Math.max(x1, p[i]);
      y0 = Math.min(y0, p[i + 1]); y1 = Math.max(y1, p[i + 1]);
    }
    if (!isFinite(x0)) return;
    const cam = stage.scene.camera;
    cam.target = [(x0 + x1) / 2, (y0 + y1) / 2, 0.3];
    cam.dist = clamp(Math.max(x1 - x0, y1 - y0) * 1.1, 2, 25);
    cam.maxDist = 40;
    cam.pitch = 0.75;
  }

  async function loadBlocks() {
    status = await api("/api/mapping/raum3d");
    $("r3-rec").classList.toggle("on", !!status.aufnahme);
    $("r3-rec").textContent = status.aufnahme ? "● Aufnahme läuft" : "● 3D-Aufnahme";
    if (!status.verfuegbar || !status.anzahl) return false;
    const response = await fetch("/api/mapping/raum3d/bloecke", { cache: "no-store" });
    if (!response.ok) return false;
    const buf = await response.arrayBuffer();
    const view = new DataView(buf);
    const n = Math.floor(buf.byteLength / 16);
    const voxel = Number(status.voxel_m) || 0.03;
    const pos = new Float32Array(n * 3), rgb = new Float32Array(n * 4);
    let colored = 0;
    for (let i = 0; i < n; i++) {
      const o = i * 16;
      pos[i * 3] = (view.getInt16(o, true) + 0.5) * voxel;
      pos[i * 3 + 1] = (view.getInt16(o + 2, true) + 0.5) * voxel;
      pos[i * 3 + 2] = (view.getInt16(o + 4, true) + 0.5) * voxel;
      rgb[i * 4] = view.getUint8(o + 8) / 255;
      rgb[i * 4 + 1] = view.getUint8(o + 9) / 255;
      rgb[i * 4 + 2] = view.getUint8(o + 10) / 255;
      rgb[i * 4 + 3] = view.getUint8(o + 11) ? 1 : 0;
      if (rgb[i * 4 + 3]) colored++;
    }
    const first = !data || data.preview;
    data = { pos, rgb, voxel, preview: false };
    $("r3-count").textContent = n.toLocaleString("de-DE");
    $("r3-color").textContent = n ? `${Math.round((colored / n) * 100)} %` : "–";
    $("r3-status").textContent = status.text || `3D-Modell der Karte „${status.karte || "?"}“`;
    if (first) frameCamera();
    apply();
    return true;
  }

  // without a 3d recording: extrude the walls of the 2d map, so there is something to see
  async function loadPreview() {
    let payload;
    try { payload = await api("/api/mapping/map"); } catch { payload = null; }
    if (!payload || !payload.data_b64) {
      $("r3-status").textContent = "Noch keine Karte — erst kartieren, dann entsteht das 3D-Modell.";
      return;
    }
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
          pos.push(wx, wy, 0); rgb.push(0.25, 0.4, 0.8, 1); alpha.push(0.35);
        }
      }
    }
    data = { pos: new Float32Array(pos), rgb: new Float32Array(rgb), alpha, voxel: res, preview: true };
    $("r3-count").textContent = "–";
    $("r3-color").textContent = "–";
    $("r3-status").textContent = "Vorschau aus der 2D-Karte — mit „3D-Aufnahme“ entsteht beim Fahren das echte Modell.";
    frameCamera();
    apply();
  }

  async function load() {
    let ok = false;
    try { ok = await loadBlocks(); } catch { ok = false; }
    if (!ok && !data) await loadPreview();
  }

  hooks.raum3d = {
    enter() {
      if (!stage) {
        try {
          const scene = new Robot3D.Scene3D($("c-raum3d"), { dist: 6, pitch: 0.75, yaw: -1.2, target: [0, 0, 0.3], autoRotate: 0.08, minDist: 0.5, maxDist: 40 });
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
      load();
      refresh = setInterval(() => { if (status && status.aufnahme) load(); }, 4000);
    },
    leave() { clearInterval(refresh); },
    frame(dt) {
      if (!stage) return;
      // the robot stands where it is in the map, twice its size so it can be found
      const k = live.state && live.state.karte;
      const pose = k && k.pose;
      robotNode.visible = !!pose;
      if (pose) {
        const { M4 } = Robot3D;
        robotNode.local = M4.multiply(M4.translation(pose.x, pose.y, 0), M4.multiply(M4.rotation(0, 0, 1, (pose.winkel * Math.PI) / 180), M4.scaling(2, 2, 2)));
      }
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 5.5, tiltDegrees());
      stage.scene.render(dt);
    },
  };

  $("r3-colors").addEventListener("click", () => {
    realColors = !realColors;
    $("r3-colors").textContent = realColors ? "Farben: echt" : "Farben: Höhe";
    apply();
  });
  $("r3-rec").addEventListener("click", async () => {
    try {
      await api("/api/mapping/raum3d/aufnahme", { json: { aktiv: !(status && status.aufnahme) } });
      await load();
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
      return;
    }
    const seen = new Map();
    for (const o of s.objekte || []) {
      const prev = seen.get(o.klasse);
      if (!prev || o.score > prev.score) seen.set(o.klasse, { score: o.score, n: (prev ? prev.n : 0) + 1 });
      else prev.n++;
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

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
}

// --- 8: interaction with skeleton overlay ------------------------------------------
(() => {
  const img = $("ia-img");
  const canvas = $("ia-skel");
  const ctx = canvas.getContext("2d");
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
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    if (!people.length || !img.naturalWidth) return;
    // the image is letterboxed (object-fit: contain)
    const s = Math.min(w / img.naturalWidth, h / img.naturalHeight);
    const iw = img.naturalWidth * s, ih = img.naturalHeight * s;
    const ox = (w - iw) / 2, oy = (h - ih) / 2;
    const P = (p) => [ox + p[0] * iw, oy + p[1] * ih];
    for (const person of people) {
      const color = person.ziel ? "#2de2c4" : "#8cc4ff";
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

  function updateState() {
    const ia = (live.state && live.state.interaktion) || {};
    const mode = ia.aktiv ? ia.modus : null;
    document.querySelectorAll("#gestures .gesture").forEach((g) => g.classList.toggle("on", g.dataset.mode === mode));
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

// --- 9: voice --------------------------------------------------------------------------
(() => {
  let lastHeard = null, lastSaid = null;
  function freshen(el) {
    const bubble = el.closest(".bubble");
    bubble.classList.remove("fresh");
    void bubble.offsetWidth;
    bubble.classList.add("fresh");
  }
  function updateState() {
    const sp = (live.state && live.state.sprache) || {};
    const st = (live.state && live.state.stimme) || {};
    const mic = $("mic");
    mic.classList.toggle("live", !!sp.verfuegbar);
    mic.classList.toggle("awake", !!sp.geweckt);
    mic.classList.toggle("off", !sp.verfuegbar);
    if (sp.gehoert && sp.gehoert !== lastHeard) {
      lastHeard = sp.gehoert;
      // highlight the wake word
      $("vo-heard").innerHTML = `„${escapeHtml(sp.gehoert).replace(/\brobi\b/gi, '<span style="color:#2de2c4">$&</span>')}“`;
      freshen($("vo-heard"));
    } else if (!lastHeard) {
      $("vo-heard").textContent = sp.verfuegbar ? "Sag „Robi …“" : sp.pause ? `Mikrofon pausiert: ${sp.pause}` : "Mikrofon nicht verfügbar";
    }
    const cmd = $("vo-cmd");
    cmd.hidden = !sp.befehl;
    if (sp.befehl) cmd.textContent = `→ Befehl: ${sp.befehl}`;
    if (st.text && st.text !== lastSaid) {
      lastSaid = st.text;
      $("vo-said").textContent = `„${st.text}“`;
      freshen($("vo-said"));
    }
    $("vo-said").closest(".bubble").style.boxShadow = st.spricht ? "0 0 40px rgba(120,90,255,0.45)" : "";
  }
  hooks.sprache = { state: updateState, enter: updateState };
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
      verdict.style.borderColor = v.stufe === "notfall" ? "var(--danger)" : v.stufe === "unbekannt" ? "var(--line)" : "var(--ok)";
    }
    if (s.alarm && v) $("hb-alarm-text").textContent = v.text;
  }, 1000);

  function updateState() {
    const hb = (live.state && live.state.healthbot) || {};
    const z = alias[hb.zustand] || hb.zustand;
    const idx = order.indexOf(z);
    const finished = ["ansprechbar", "unauffaellig"].includes(hb.zustand);
    document.querySelectorAll("#hb-steps li").forEach((li, i) => {
      li.classList.toggle("now", i === idx);
      li.classList.toggle("done", (idx >= 0 && i < idx) || (finished && i < 5));
    });
    $("hb-status").textContent = hb.aktiv ? `Läuft · ${hb.schritt || hb.zustand}` : hb.schritt || (hb.zustand && hb.zustand !== "bereit" ? hb.zustand : "Bereit");
    $("hb-alarm").hidden = !hb.alarm;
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
    flash(button, e);
    button.disabled = true;
    const time = new Date().toLocaleTimeString("de-DE", { hour: "2-digit", minute: "2-digit" });
    const text = `👋 Grüße aus der Präsentation! Robi ist live dabei (${time} Uhr).`;
    $("tg-status").textContent = "Sende …";
    $("tg-status").classList.remove("warn");
    try {
      await api("/telegram/send", { json: { text, markdown: false } });
      const msg = document.createElement("div");
      msg.className = "msg";
      msg.innerHTML = `${escapeHtml(text)}<time>${time}</time>`;
      $("tg-chat").append(msg);
      const chat = $("tg-chat");
      while (chat.children.length > 6) chat.firstElementChild.remove();
      $("tg-status").textContent = "Gesendet — schaut aufs Handy!";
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
        stage = robotStage("c-danke", { dist: 1.15, pitch: 0.38, yaw: -0.6, target: [0, 0, -0.07], autoRotate: 0.35, floorRadius: 0.55 });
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
        col.set([0.5 + 0.5 * (i % 3 === 0), 0.6, 1.0, fade], i * 4);
      });
      stage.scene.setCloud(cloud, pos, col);
      stage.robot.animate(dt, motion.vx, motion.vy, motion.omega, 5.5, tiltDegrees());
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
  // smooth the half second state updates so the wheels do not jump
  const s = live.state || {};
  const k = Math.min(1, dt * 6);
  motion.vx += ((Number(s.vx) || 0) - motion.vx) * k;
  motion.vy += ((Number(s.vy) || 0) - motion.vy) * k;
  motion.omega += ((Number(s.omega) || 0) - motion.omega) * k;
  if (!document.hidden && slides[current]) {
    const hook = hooks[slides[current].dataset.id];
    if (hook && hook.frame) hook.frame(dt);
  }
  requestAnimationFrame(loop);
}

buildDots();
// ?alle shows every step right away, handy for rehearsing
go(clamp(parseInt(location.hash.slice(1), 10) - 1 || 0, 0, slides.length - 1), new URLSearchParams(location.search).has("alle"));
connect();
requestAnimationFrame(loop);
