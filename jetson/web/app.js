// UGV teleop, web: talks to teleop_web.py over a WebSocket, plays the camera's H.264 live, sends the keys you hold.
"use strict";

const $ = (id) => document.getElementById(id);
const MOTOR_STATE = ["off", "idle", "run", "noload", "FAULT", "probe"];
const DRIVE_KEYS = new Set(["w", "a", "s", "d", "q", "e", "z", "c", "up", "down", "left", "right"]);
const ARROWS = { ArrowUp: "up", ArrowDown: "down", ArrowLeft: "left", ArrowRight: "right" };
const PAD_DIRS = { "1,0": "w", "-1,0": "s", "0,-1": "a", "0,1": "d", "1,-1": "q", "1,1": "e", "-1,-1": "z", "-1,1": "c" };

let ws = null;
let st = null;            // latest state from the server
let rtt = null;           // WebSocket round trip, ms
const held = new Set();   // drive keys held on the keyboard
const padHeld = new Set(); // drive keys held on the on-screen pad

// ------------------------------------------------------------------ connection

function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.onopen = () => {
    $("conn").textContent = "connected";
    startFeed();
  };
  ws.onclose = () => {
    $("conn").textContent = "disconnected, retrying…";
    setTimeout(connect, 1000);
  };
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.t === "state") {
      // the trail comes once a second (it's the longest part): keep the last one in between
      if (m.nav && m.nav.trail_kept && st && st.nav && st.nav.trail) m.nav.trail = st.nav.trail;
      st = m; render();
    }
    else if (m.t === "pong") rtt = performance.now() - m.ts;
    else if (m.t === "settings") settingsSaved(m);
  };
}

function send(obj) {
  if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj));
}

function cmd(k, v) { send({ t: "cmd", k, v }); }

function sendHeld() {
  send({ t: "held", keys: [...new Set([...held, ...padHeld])] });
}

// While anything is held, repeat the set every 100 ms. The server lets go of a browser's keys if it goes quiet
// for 0.5 s (tab closed, laptop asleep, network gone), so nothing can stay stuck down.
setInterval(() => { if (held.size || padHeld.size) sendHeld(); }, 100);
setInterval(() => send({ t: "ping", ts: performance.now() }), 1000);

function releaseAll() {
  held.clear();
  padHeld.clear();
  sendHeld();
}
window.addEventListener("blur", releaseAll);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });

// ------------------------------------------------------------------ keyboard

function keyName(e) {
  if (ARROWS[e.key]) return ARROWS[e.key];
  return e.key.length === 1 ? e.key.toLowerCase() : e.key;
}

const typing = (e) => e.target.closest && e.target.closest("input, select, textarea");

document.addEventListener("keydown", (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return; // leave browser shortcuts alone
  if (typing(e)) { if (e.key === "Escape") e.target.blur(); return; } // typing a setting never drives
  const k = keyName(e);
  if (DRIVE_KEYS.has(k)) {
    e.preventDefault();
    if (!held.has(k)) { held.add(k); sendHeld(); }
    return;
  }
  if (e.repeat) return;
  const speed = st ? st.drive.speed : 0.4;
  switch (k) {
    case " ": e.preventDefault(); releaseAll(); cmd("stop"); break;
    case "g": cmd("arm"); break;
    case "b": releaseAll(); cmd("disarm"); break;
    case "x": releaseAll(); cmd("estop"); break;
    case "l": cmd("latch"); break;
    case "r": cmd("rec"); break;
    case "m": cmd("marker"); break;
    case "v": toggleView(); break;
    case "n": cmd("nav", "toggle"); break;
    case "h": cmd("nav", "home"); break;
    case "-": case "_": cmd("speed", speed - 0.05); break;
    case "=": case "+": cmd("speed", speed + 0.05); break;
    case "[": case "{": cmd("turn_speed", (st ? st.drive.turn_speed : 0.4) - 0.05); break;
    case "]": case "}": cmd("turn_speed", (st ? st.drive.turn_speed : 0.4) + 0.05); break;
    default:
      if (/^[0-9]$/.test(k)) cmd("speed", k === "0" ? 1 : Number(k) / 10);
  }
});

document.addEventListener("keyup", (e) => {
  const k = keyName(e);
  if (held.delete(k)) sendHeld();
});

// ------------------------------------------------------------------ on-screen controls

for (const b of document.querySelectorAll("#pad button")) {
  const k = b.dataset.k;
  if (k === "x") { b.addEventListener("click", () => { releaseAll(); cmd("estop"); }); continue; }
  const up = () => { if (padHeld.delete(k)) sendHeld(); };
  b.addEventListener("pointerdown", (e) => { e.preventDefault(); b.setPointerCapture(e.pointerId); padHeld.add(k); sendHeld(); });
  b.addEventListener("pointerup", up);
  b.addEventListener("pointercancel", up);
  b.addEventListener("lostpointercapture", up);
}
$("btnArm").onclick = () => cmd("arm");
$("btnDisarm").onclick = () => { releaseAll(); cmd("disarm"); };
$("btnStop").onclick = () => { releaseAll(); cmd("stop"); };
$("btnEstop").onclick = () => { releaseAll(); cmd("estop"); };
$("btnRec").onclick = () => cmd("rec");
$("btnMark").onclick = () => cmd("marker");
$("btnView").onclick = () => toggleView();
$("btnCamOn").onclick = () => cmd("camera", "on");
$("btnCamRestart").onclick = () => cmd("camera", "restart");
for (const b of document.querySelectorAll("button")) b.addEventListener("keydown", (e) => {
  if (e.key === " " || e.key === "Enter") e.preventDefault(); // space is stop, not "click the focused button"
});

// ------------------------------------------------------------------ camera feed

// The live view is the camera's own H.264 stream (the same frames that get recorded), repackaged by the Jetson as
// fragmented MP4 and decoded here with Media Source Extensions. Watching is what makes the camera run: with the view
// hidden (v) and nothing recording, the OAK is idle.
let viewOn = localStorage.getItem("ugvView") !== "off";
const player = { ws: null, ms: null, sb: null, queue: [], last: 0, error: "", stat: null, behind: 0 };

function stopFeed() {
  const p = player, v = $("feed");
  if (p.ws) { const ws = p.ws; p.ws = null; ws.close(); }
  p.ms = p.sb = null;
  p.queue = [];
  if (v.getAttribute("src")) { URL.revokeObjectURL(v.src); v.removeAttribute("src"); v.load(); }
}

function startFeed() {
  stopFeed();
  if (!viewOn) return;
  const MS = window.ManagedMediaSource || window.MediaSource;
  if (!MS) { player.error = "this browser can't play the live view (no Media Source Extensions)"; return; }
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/live`);
  ws.binaryType = "arraybuffer";
  player.ws = ws;
  ws.onmessage = (ev) => {
    if (player.ws !== ws) return;
    if (typeof ev.data === "string") {
      const m = JSON.parse(ev.data);
      if (m.t === "init") newSource(m); // first frame, or the camera restarted: a fresh decoder
      else if (m.t === "stat") { player.stat = m; renderDelay(); }
      return;
    }
    player.queue.push(ev.data);
    pump();
  };
  ws.onclose = () => { if (player.ws === ws) { player.ws = null; setTimeout(() => { if (viewOn && !player.ws) startFeed(); }, 1500); } };
}

function newSource(m) {
  const MS = window.ManagedMediaSource || window.MediaSource;
  const type = `video/mp4; codecs="${m.codec}"`;
  if (!MS.isTypeSupported(type)) { player.error = `this browser can't decode ${m.codec} (${m.w}×${m.h})`; return; }
  player.error = "";
  const v = $("feed");
  if (v.getAttribute("src")) URL.revokeObjectURL(v.src);
  const ms = new MS();
  player.ms = ms; player.sb = null;
  player.queue = player.queue.slice(-1); // keep the init segment that follows this message
  v.disableRemotePlayback = true;
  v.src = URL.createObjectURL(ms);
  ms.addEventListener("sourceopen", () => {
    if (player.ms !== ms) return;
    const sb = ms.addSourceBuffer(type);
    sb.mode = "sequence"; // fragments play back to back, so a skip (slow Wi-Fi) leaves no gap to stall on
    sb.addEventListener("updateend", pump);
    player.sb = sb;
    pump();
  }, { once: true });
}

function pump() {
  const sb = player.sb;
  if (!sb || sb.updating || !player.queue.length) return;
  try {
    sb.appendBuffer(player.queue.shift());
    player.last = performance.now();
  } catch (e) {
    player.error = `live view: ${e.name}`;
    startFeed(); // start over: new init segment, next keyframe
  }
}

// Stay live: play a little fast when slightly behind, jump to the newest frame when well behind, keep playing,
// and drop what's long gone.
setInterval(() => {
  const v = $("feed"), sb = player.sb;
  if (!sb || !v.buffered.length) return;
  const end = v.buffered.end(v.buffered.length - 1);
  const behind = end - v.currentTime;
  player.behind = player.behind * 0.8 + behind * 0.2;
  if (behind > 0.4) v.currentTime = Math.max(0, end - 0.04);
  v.playbackRate = behind > 0.12 ? 1.25 : 1;
  if (v.paused) v.play().catch(() => {});
  const start = v.buffered.start(0);
  if (!sb.updating && v.currentTime - start > 20) sb.remove(start, v.currentTime - 5);
}, 150);

// How late the picture is, by stage: camera -> Jetson, waiting on the Jetson, and buffered in this browser.
// (Wi-Fi transit isn't in it; it's a few ms when the link keeps up, and shows up as Jetson waiting when it doesn't.)
function renderDelay() {
  const s = player.stat, el = $("feedDelay");
  if (!s || s.cam == null || !viewOn) { el.classList.add("hidden"); return; }
  const br = Math.round(player.behind * 1000);
  const total = s.cam + s.jet + br;
  el.classList.remove("hidden");
  el.classList.toggle("warn", total > 400);
  el.textContent = `delay ~${total} ms`;
  if (total > 400) { // say where, without hovering
    const worst = [[s.cam, "camera → Jetson"], [s.jet, "Jetson"], [br, "browser"]].sort((a, b) => b[0] - a[0])[0];
    el.textContent += ` (${worst[1]} ${worst[0]} ms)`;
  }
  el.title = `camera → Jetson ${s.cam} ms · waiting on Jetson ${s.jet} ms · buffered in browser ${br} ms`
    + ` · sending ${(s.kbps / 1000).toFixed(1)} Mbit/s` + (s.skips ? ` · skipped ahead ${s.skips}× (network too slow)` : "");
  if (s.skips) el.textContent += ` · skipping (Wi-Fi too slow)`;
}

function toggleView() {
  viewOn = !viewOn;
  localStorage.setItem("ugvView", viewOn ? "on" : "off");
  if (viewOn) startFeed(); else stopFeed();
  player.stat = null; renderDelay();
  if (st) renderCamera();
}

// ------------------------------------------------------------------ rendering

const resName = ([w, h]) => (h >= 2160 ? "4K" : h >= 1440 ? "2K" : `${h}p`);

const esc = (s) => String(s).replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[c]));
const sign = (v) => (v > 0) - (v < 0);
const mmss = (s) => `${String(Math.floor(s / 60)).padStart(2, "0")}:${String(Math.floor(s % 60)).padStart(2, "0")}`;
const fmt = (v, d = 2) => (v >= 0 ? "+" : "") + Number(v).toFixed(d);

function setBar(el, v) {
  const [neg, , pos] = el.children;
  const w = Math.min(1, Math.abs(v)) * 100;
  neg.style.width = v < 0 ? `${w}%` : "0";
  pos.style.width = v > 0 ? `${w}%` : "0";
}

function gauge(el, frac, n, color) {
  if (el.children.length !== n) el.innerHTML = "<i></i>".repeat(n);
  const on = Math.round(Math.max(0, Math.min(1, frac)) * n);
  [...el.children].forEach((c, i) => c.classList.toggle("on", i < on));
  if (color) el.style.setProperty("--c", color);
}

function badge(text, cls) { return `<span class="badge ${cls}">${text}</span>`; }

let blink = 0;
setInterval(() => { blink ^= 1; if (st) renderRecBadge(); }, 500);
setInterval(() => { $("clock").textContent = new Date().toLocaleTimeString([], { hour12: false }); }, 250);

function renderRecBadge() {
  const b = $("recBadge");
  if (st.rec.active) {
    b.className = `rec-badge on${blink ? " blink" : ""}`;
    b.textContent = `● REC ${mmss(st.rec.secs)}`;
  } else {
    b.className = "rec-badge off";
    b.textContent = st.rec.saving ? "◌ saving…" : st.rec.pending ? "⏳ camera starting…" : "○ not recording";
  }
}

let wasBusy = null;

function render() {
  renderRecBadge();
  renderMascot();
  const busy = st.rec.active || st.rec.saving;
  if (busy !== wasBusy) { wasBusy = busy; loadFiles(); } // a recording started or finished saving
  renderRover();
  renderDrive();
  renderCamera();
  renderRecording();
  renderNav();
  renderSys();
  renderLog(st.log);
  renderSettings();
}

function renderSys() {
  const s = st.sys || {}, out = [];
  const chip = (label, val, cls = "", opt = false) =>
    out.push(`<span class="${cls}${opt ? " opt" : ""}"><b>${label}</b>${val}</span>`);
  const lvl = (v, hot, bad) => (v >= bad ? "bad" : v >= hot ? "hot" : "");
  if (s.cpu != null) chip("CPU", `${s.cpu}%`, lvl(s.cpu, 80, 95));
  if (s.gpu != null) chip("GPU", `${s.gpu}%`, lvl(s.gpu, 80, 95), true);
  if (s.mem) chip("RAM", `${s.mem[0].toFixed(1)}/${s.mem[1].toFixed(0)} GB`, lvl(s.mem[0] / s.mem[1], 0.8, 0.92));
  if (s.temp != null) chip("🌡", `${s.temp}°C`, lvl(s.temp, 75, 88));
  if (s.disk != null) chip("disk", `${s.disk < 10 ? s.disk.toFixed(1) : Math.round(s.disk)} GB free`,
    s.disk < 2 ? "bad" : s.disk < 8 ? "hot" : "", true);
  const html = out.join("");
  const bar = $("sysBar");
  if (bar.innerHTML !== html) bar.innerHTML = html;
  bar.title = `the Jetson's load${s.temp_of ? ` · hottest sensor: ${s.temp_of}` : ""}`;
}

function renderRover() {
  const r = st.rover, t = r.tel;
  $("link").innerHTML = r.connected
    ? `<span class="ok">● ${esc(r.port)}</span> <span class="dim">${r.hz.toFixed(0)} Hz</span>`
    : `<span class="warn">○ searching for the board on USB…</span>`;
  if (!t) {
    $("state").innerHTML = badge("NO TELEMETRY", "grey");
    $("batt").innerHTML = $("imu").innerHTML = "";
    $("motors").innerHTML = "";
    return;
  }
  if (t.es) $("state").innerHTML = `${badge("E-STOP", "red")} <span class="bad">${esc(t.why || "")}</span> <span class="dim">g to arm and clear</span>`;
  else if (t.arm) $("state").innerHTML = `${badge("ARMED", "green")} <span class="dim">${t.fs ? "failsafe: idle" : "driver " + esc(t.src || "-")} · allowed ${esc(t.lock || "-")}</span>`;
  else $("state").innerHTML = `${badge("DISARMED", "yellow")} <span class="dim">press g to arm</span>`;

  if (t.pw && t.pw.ok) {
    const pct = t.pw.pct || 0;
    const col = pct > 40 ? "var(--green)" : pct > 15 ? "var(--yellow)" : "var(--red)";
    $("batt").innerHTML = `<span class="gauge batt-gauge" id="battGauge"></span> <span style="color:${col}">${pct.toFixed(0)}%  ${t.pw.v.toFixed(2)} V  ${t.pw.a.toFixed(1)} A</span>`;
    gauge($("battGauge"), pct / 100, 10, col);
  } else $("batt").innerHTML = `<span class="dim">no INA226</span>`;

  $("imu").innerHTML = t.imu && t.imu.ok && t.imu.e
    ? `hdg ${t.imu.e[0].toFixed(1)}°  roll ${fmt(t.imu.e[1], 1)}°  pitch ${fmt(t.imu.e[2], 1)}°`
    : `<span class="dim">no BNO055</span>`;

  const m = t.m;
  if (m && m.d) {
    const box = $("motors");
    if (box.children.length !== 4) {
      box.innerHTML = [0, 1, 2, 3].map((i) =>
        `<div class="row"><span class="k strong">M${i + 1}</span><span class="sbar mbar"><i class="neg"></i><b></b><i class="pos"></i></span>` +
        `<span class="v num d"></span><span class="v num a"></span><span class="v s"></span></div>`).join("");
    }
    [...box.children].forEach((row, i) => {
      setBar(row.querySelector(".sbar"), m.d[i]);
      row.querySelector(".d").textContent = fmt(m.d[i]);
      row.querySelector(".a").textContent = `${m.a[i].toFixed(1).padStart(5)} A`;
      const s = MOTOR_STATE[m.s[i]] || "?";
      const el = row.querySelector(".s");
      el.textContent = s;
      el.className = `v s ${s === "FAULT" ? "bad" : s === "noload" ? "warn" : s === "run" ? "ok" : "dim"}`;
    });
  }
}

function renderDrive() {
  const d = st.drive;
  setBar($("barY"), d.cmd[0]);
  setBar($("barX"), d.cmd[1]);
  $("valY").textContent = fmt(d.cmd[0]);
  $("valX").textContent = fmt(d.cmd[1]);
  gauge($("speedGauge"), d.speed, 25, "var(--cyan)");
  $("speedVal").textContent = `${Math.round(d.speed * 100)}%`;
  gauge($("turnGauge"), d.turn_speed, 25, "var(--lavender)");
  $("turnVal").textContent = `${Math.round(d.turn_speed * 100)}%` +
    (st.nav && st.nav.resp ? ` · ~${Math.round(st.nav.resp[1] * d.turn_speed)}°/s` : "");
  $("mode").innerHTML = d.latch
    ? `${badge("LATCH", "yellow")} <span class="dim">keys keep driving until space</span>`
    : `${badge("HOLD", "cyan")} <span class="dim">drives while a key is held</span>`;

  const active = PAD_DIRS[`${sign(d.dir[0])},${sign(d.dir[1])}`];
  for (const b of document.querySelectorAll("#pad button")) {
    if (b.dataset.k === "x") b.classList.toggle("idle", !active);
    else b.classList.toggle("lit", b.dataset.k === active);
  }

  const rateOk = d.rate === 0 || d.rate > 0.8 * d.target;
  const gapCls = d.gap < 120 ? "ok" : d.gap < 300 ? "warn" : "bad";
  const rttCls = rtt == null ? "dim" : rtt < 100 ? "ok" : rtt < 250 ? "warn" : "bad";
  $("health").innerHTML =
    `<span class="${rateOk ? "ok" : "warn"}">${d.rate.toFixed(0)} cmd/s</span>  ` +
    `<span class="${gapCls}">gap ${d.gap} ms</span>  ` +
    `<span class="${d.failsafe ? "bad" : "ok"}">failsafe ${d.failsafe}</span>  ` +
    `<span class="${rttCls}">link ${rtt == null ? "–" : rtt.toFixed(0) + " ms"}</span>`;

  const recBtn = $("btnRec");
  recBtn.innerHTML = st.rec.active ? "■ stop &amp; save <kbd>r</kbd>"
    : st.rec.pending ? "⏳ waiting for camera… (cancel) <kbd>r</kbd>" : "● start recording <kbd>r</kbd>";
  recBtn.classList.toggle("on", st.rec.active);
}

function renderCamera() {
  const c = st.cam;
  const live = c.on && c.running && c.status.includes("USB");
  const flowing = viewOn && live && performance.now() - player.last < 2000 && $("feed").readyState >= 2;
  $("btnView").innerHTML = viewOn ? `🙈 hide live view <kbd>v</kbd>` : `👀 show live view <kbd>v</kbd>`;
  $("btnView").classList.toggle("green", !viewOn);
  $("btnCamOn").classList.toggle("hidden", c.on);
  $("btnCamRestart").classList.toggle("hidden", !c.on);
  // The feed keeps showing its last picture when frames stop: cover it, and say why.
  $("feedEmpty").classList.toggle("hidden", flowing);
  $("feed").classList.toggle("stale", !flowing);
  const res = resName(c.rec);
  $("feedRec").classList.toggle("hidden", !st.rec.active || !c.on);
  $("feedRec").textContent = `● REC ${[c.video ? res : "", c.depth_now ? "depth" : ""].filter(Boolean).join(" + ") || "telemetry"}`;
  $("feedRes").textContent = `${c.rec[0]}×${c.rec[1]} H.264 · ${(c.kbps / 1000).toFixed(0)} Mbit/s`;
  const dim = (t) => `<span class="dim">${t}</span>`;
  if (!c.on) {
    $("feedEmo").textContent = "😴"; $("feedMsg").textContent = "camera is off";
    $("feedSub").textContent = "started with --no-camera: “turn camera on” to allow it";
    $("camStatus").innerHTML = dim("○ off");
    $("fps4k").innerHTML = $("fpsDepth").innerHTML = dim("—");
    $("fpsView").innerHTML = dim(String(c.viewers));
    $("camRec").innerHTML = dim(`no video${st.rec.active ? " (telemetry only)" : ""}`);
    return;
  }
  if (!viewOn) {
    $("feedEmo").textContent = "🙈"; $("feedMsg").textContent = "live view hidden";
    $("feedSub").textContent = (st.rec.active ? "the camera is still recording"
      : c.running ? "someone else is watching, so the camera is running" : "the camera is resting: it only runs to record or be watched")
      + " · press v to show";
  } else if (!flowing) {
    const err = c.status.startsWith("error");
    $("feedEmo").textContent = player.error ? "😕" : err ? "🤕" : "⏳";
    $("feedMsg").textContent = player.error ? "can't play the live view" : err ? "camera crashed, restarting…"
      : live ? "waiting for the first keyframe…" : "waking the camera…";
    $("feedSub").textContent = player.error || (err ? c.status.replace(/^error: /, "") : "");
  }
  const cls = c.status.startsWith("error") ? "bad" : live ? "ok" : "warn";
  $("camStatus").innerHTML = c.running || c.status.startsWith("error")
    ? `<span class="${cls}">${live ? "●" : "○"} ${esc(c.status)}</span>`
    : dim("○ resting (not needed: nobody watching or recording)");
  const f = (v, target) => v == null ? dim("—") :
    `<span class="${v >= 0.8 * target ? "ok" : "warn"}">${v.toFixed(1)} fps</span>`;
  $("fps4k").innerHTML = f(c.fps.video, c.target);
  $("fpsDepth").innerHTML = !c.depth ? dim("off") : c.depth_now ? f(c.fps.depth, c.depth_fps) : dim("when recording");
  if (!c.colour_now) $("fps4k").innerHTML = dim(c.running ? "not needed" : "—");
  $("fpsView").innerHTML = `${c.viewers}`;
  $("camRec").innerHTML = st.rec.active
    ? `<span class="bad">saving ${[c.video ? `${res} H.264` : "", c.depth_now ? "depth" : ""].filter(Boolean).join(" + ") || "telemetry only"}</span>`
    : dim(c.running ? "live only (not saved)" : "–");
}

function renderRecording() {
  const r = st.rec;
  if (r.active) {
    $("recHead").innerHTML = `<span class="bad strong">${blink ? "●" : "○"} RECORDING</span>&nbsp;&nbsp;` +
      `<span class="strong num">${mmss(r.secs)}   ${r.mb.toFixed(1)} MB   ${(r.mb / Math.max(1, r.secs)).toFixed(1)} MB/s</span>`;
  } else {
    $("recHead").innerHTML = r.saving ? `<span class="warn">◌ saving…</span>`
      : r.pending ? `<span class="warn strong">⏳ starts when the camera is ready…</span>`
      : `<span class="dim strong">○ not recording</span>`;
  }
  $("recFile").textContent = r.path ? r.path.split("/").pop() : r.outdir;
  $("recFile").title = r.path || r.outdir;
  const c = st.cam, dimS = (t) => `<span class="dim">${t}</span>`;
  $("recVideo").innerHTML = r.active
    ? (c.video ? `${r.video} frames ${resName(c.rec)} H.264` : dimS("no colour video"))
      + " · " + (c.depth ? `${r.depth} depth` : dimS("no depth"))
    : dimS("–");
  for (const [id, key] of [["recWantVideo", "video"], ["recWantDepth", "depth"]]) {
    const box = $(id);
    if (document.activeElement !== box) box.checked = c[key];
  }
  if (!c.video && !c.depth) $("recVideo").innerHTML = dimS(r.active ? "telemetry only" : "telemetry only (nothing ticked)");
  $("recMarks").textContent = r.markers;
  const qCls = r.dropped ? "bad" : r.queue > r.qmax / 2 ? "warn" : "dim";
  $("recQueue").innerHTML = `<span class="${qCls}">${r.queue}/${r.qmax}${r.dropped ? `   dropped ${r.dropped}` : ""}</span>`;
}

function renderLog(items) {
  if (!items || !items.length) return;
  const box = $("log");
  const atBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
  for (const [ts, lvl, msg] of items) {
    const div = document.createElement("div");
    div.innerHTML = `<span class="t">${ts}</span><span class="${lvl === "e" ? "e" : lvl === "w" ? "w" : ""}">${esc(msg)}</span>`;
    box.appendChild(div);
  }
  while (box.children.length > 300) box.firstChild.remove();
  if (atBottom) box.scrollTop = box.scrollHeight;
}

// ------------------------------------------------------------------ mascot

function renderMascot() {
  const m = $("mascot"), t = st.rover.tel;
  m.classList.toggle("driving", st.drive.cmd[0] !== 0 || st.drive.cmd[1] !== 0);
  m.classList.toggle("reverse", st.drive.cmd[0] < 0);
  m.classList.toggle("recording", st.rec.active);
  m.classList.toggle("estop", !!(t && t.es));
}

// ------------------------------------------------------------------ recordings list

const bytes = (n) => n >= 1e9 ? `${(n / 1e9).toFixed(2)} GB` : n >= 1e6 ? `${(n / 1e6).toFixed(1)} MB` : `${Math.max(1, Math.round(n / 1e3))} kB`;
const dur = (s) => s >= 3600 ? `${Math.floor(s / 3600)} h ${Math.floor(s % 3600 / 60)} min`
  : s >= 60 ? `${Math.floor(s / 60)} min ${Math.round(s % 60)} s` : `${Math.round(s)} s`;

function when(iso) {
  const d = new Date(iso), now = new Date();
  const time = d.toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit", hour12: false });
  const day = new Date(now.getFullYear(), now.getMonth(), now.getDate());
  const diff = Math.round((day - new Date(d.getFullYear(), d.getMonth(), d.getDate())) / 864e5);
  const date = diff === 0 ? "Today" : diff === 1 ? "Yesterday"
    : d.toLocaleDateString([], { weekday: "short", day: "numeric", month: "short", year: d.getFullYear() === now.getFullYear() ? undefined : "numeric" });
  return `${date}, ${time}`;
}

async function loadFiles() {
  try {
    const r = await fetch("/api/recordings", { cache: "no-store" });
    renderFiles(await r.json());
  } catch (e) {
    $("filesSummary").textContent = "couldn't load the list";
  }
}
setInterval(loadFiles, 5000);

function renderFiles(data) {
  const items = data.items;
  const total = items.reduce((a, i) => a + i.bytes, 0);
  $("filesSummary").textContent = items.length
    ? `${items.length} recording${items.length === 1 ? "" : "s"} · ${bytes(total)} · ${data.dir}`
    : data.dir;
  if (data.disk) {
    const used = 1 - data.disk.free / data.disk.total;
    const col = used < 0.8 ? "var(--mint)" : used < 0.95 ? "var(--butter)" : "var(--red)";
    $("disk").innerHTML = `<span class="gauge" id="diskGauge"></span> ${bytes(data.disk.free)} free`;
    gauge($("diskGauge"), used, 10, col);
  }
  const box = $("files");
  if (!items.length) {
    box.innerHTML = `<div class="empty"><span class="big">🎞️</span>No recordings yet. Press <kbd>r</kbd> to make one!</div>`;
    return;
  }
  box.innerHTML = items.map((i) => `
    <div class="file${i.busy ? " busy" : ""}">
      <span class="ico">${i.busy ? "🔴" : "📼"}</span>
      <span class="info"><div class="when">${when(i.start)}</div>
        <div class="meta">${i.busy ? "recording now…" : dur(i.secs)} · ${esc(i.name)}</div></span>
      <span class="size">${bytes(i.bytes)}</span>
      ${i.busy ? `<span class="dl off">recording…</span>`
        : `<a class="dl" href="/recordings/${encodeURIComponent(i.name)}" download>⬇ download</a>`}
    </div>`).join("");
}

loadFiles();
connect();

// ------------------------------------------------------------------ settings

// The form shows the server's settings until you edit it; then it waits for "save & apply" (or "undo edits").
// Saved settings go to settings.json on the Jetson and are the defaults the next time it starts.
const form = $("settings");
let formSeq = -1;
let dirty = false;

const sizeLabel = ([w, h]) => `${w}×${h}` + ({ 2160: " (4K)", 1440: " (2K, recommended)", 1080: " (1080p)", 720: " (720p)" }[h] || "");

function fillSettings() {
  const s = st.settings, v = s.v;
  for (const [name, list] of [["record_size", s.rec_sizes]]) {
    form[name].innerHTML = list.map((z) => `<option value="${z.join("x")}">${sizeLabel(z)}</option>`).join("");
    form[name].value = v[name].join("x");
  }
  form.depth.checked = v.depth;
  form.video.checked = v.video;
  form.depth_close.checked = v.depth_close;
  const presetText = { DEFAULT: "balanced (recommended)", ROBOTICS: "robotics", FAST_ACCURACY: "only sure pixels, light",
    ACCURACY: "only sure pixels", FAST_DENSITY: "fill more, light (noisy)", DENSITY: "fill more (noisy)",
    HIGH_DETAIL: "fine detail (heavier)" };
  form.depth_preset.innerHTML = s.depth_presets.map((p) => `<option value="${p}">${presetText[p] || p}</option>`).join("");
  form.depth_preset.value = v.depth_preset;
  form.focus_mode.value = typeof v.focus === "number" ? "manual" : v.focus;
  form.focus_lens.value = typeof v.focus === "number" ? v.focus : 120;
  form.focus_lens.disabled = form.focus_mode.value !== "manual";
  for (const k of ["depth_fps", "fps", "bitrate", "speed", "turn_speed", "rate", "client_timeout", "tel_hz", "out", "nav_turn", "max_exposure", "nav_fps"])
    form[k].value = v[k];
  form.nav_explore.checked = v.nav_explore;
  form.cam_on.checked = !v.no_camera;
  form.record.checked = v.record;
  formSeq = s.seq;
  setDirty(false);
  showRanges();
  fpsHint();
}

function readSettings() {
  const num = (k) => Number(form[k].value);
  return {
    fps: num("fps"), record_size: form.record_size.value.split("x").map(Number),
    bitrate: num("bitrate"), video: form.video.checked, depth: form.depth.checked, depth_fps: num("depth_fps"),
    depth_preset: form.depth_preset.value, depth_close: form.depth_close.checked,
    focus: form.focus_mode.value === "manual" ? num("focus_lens") : form.focus_mode.value, speed: num("speed"), turn_speed: num("turn_speed"), rate: num("rate"),
    client_timeout: num("client_timeout"), tel_hz: num("tel_hz"),
    no_camera: !form.cam_on.checked, record: form.record.checked, out: form.out.value,
    nav_explore: form.nav_explore.checked, nav_turn: num("nav_turn"), max_exposure: num("max_exposure"), nav_fps: num("nav_fps"),
  };
}

function showRanges() {
  for (const el of form.querySelectorAll("[data-show]")) {
    const v = Number(form[el.dataset.show].value);
    el.textContent = "pct" in el.dataset ? `${Math.round(v * 100)}%` : v.toFixed(["nav_turn"].includes(el.dataset.show) ? 2 : 0);
  }
}

function fpsHint() { // the OAK: 30 fps above 1080p (2K, 4K), 60 at 1080p and below
  const max = Number(form.record_size.value.split("x")[0]) > 1920 ? 30 : 60;
  form.fps.max = max;
  $("fpsMax").textContent = `max ${max}`;
}

function setDirty(d) {
  dirty = d;
  form.classList.toggle("dirty", d);
  if (d) setMsg("not saved yet", "dim");
}

function setMsg(text, cls) { const m = $("settingsMsg"); m.textContent = text; m.className = `smsg ${cls}`; }

function renderSettings() {
  if (!st.settings) return;
  if (st.settings.seq !== formSeq && !dirty) fillSettings(); // someone (maybe another browser) changed them
  if (!dirty && !$("settingsMsg").textContent) setMsg(`saved in ${st.settings.file}`, "dim");
}

form.addEventListener("input", () => { setDirty(true); showRanges(); fpsHint(); form.focus_lens.disabled = form.focus_mode.value !== "manual"; });
form.addEventListener("submit", (e) => {
  e.preventDefault();
  const v = readSettings();
  if (!(v.fps >= 1 && v.fps <= Number(form.fps.max))) {
    setMsg(`✗ max fps: 1–${form.fps.max} at this recording size`, "bad"); return;
  }
  setMsg("saving…", "dim");
  send({ t: "settings", v });
});
// Quick toggles on the Recording panel: what a recording keeps. Saved like any setting.
for (const [id, key] of [["recWantVideo", "video"], ["recWantDepth", "depth"]])
  $(id).addEventListener("change", (e) => send({ t: "settings", quick: true, v: { [key]: e.target.checked } }));

$("btnRevert").onclick = () => { if (st) { fillSettings(); setMsg("edits undone", "dim"); } };

function settingsSaved(m) {
  if (m.quick) { if (!m.ok) alert(m.text); return; } // a toggle on the Recording panel: leave the form alone
  if (m.ok) { setDirty(false); formSeq = -1; } // take the server's (cleaned-up) values on the next state
  setMsg(m.ok ? `✓ ${m.text}` : `✗ ${m.text}`, m.ok ? "ok" : "bad");
}

// ------------------------------------------------------------------ navigation

// nav.py's map, drawn from above with north (+y) up. The picture of the grid comes from /api/navmap.png when it
// changes (about once a second); the rover, its path and the goal are drawn on top from the state, 10 times a second.
// Tap to send the rover there; drag to look around; the wheel or the buttons zoom.
const NAV_TEXT = {
  off: ["off", "grey"], starting: ["starting…", "yellow"], locating: ["locating…", "yellow"], mapping: ["mapping", "cyan"], planning: ["planning", "cyan"],
  driving: ["driving", "green"], blocked: ["blocked", "yellow"], lost: ["lost", "red"], waiting: ["waiting", "yellow"],
  arrived: ["arrived", "green"],
};
const nav = { scale: 40, cx: 0, cy: 0, follow: true, img: null, meta: null, v: null, loading: false, drag: null };
const navCanvas = $("navCanvas");

function navWorldToPx(x, y, W, H) { return [W / 2 + (x - nav.cx) * nav.scale, H / 2 - (y - nav.cy) * nav.scale]; }
function navPxToWorld(px, py, W, H) { return [nav.cx + (px - W / 2) / nav.scale, nav.cy - (py - H / 2) / nav.scale]; }

async function loadNavMap(v) {
  nav.loading = true;
  try {
    const r = await fetch(`/api/navmap.png?v=${v}`, { cache: "no-store" });
    if (r.ok) {
      nav.meta = JSON.parse(r.headers.get("X-Nav-Map") || "null");
      nav.img = await createImageBitmap(await r.blob());
      nav.v = v;
    }
  } catch (e) { /* next state tries again */ }
  nav.loading = false;
}

function renderNav() {
  const n = st.nav || { st: "off", on: false };
  const [label, cls] = NAV_TEXT[n.st] || [n.st, "grey"];
  const b = $("navBadge");
  b.textContent = label;
  b.className = `badge ${cls} nav-badge`;
  const on = !!n.on;
  $("btnNav").innerHTML = on ? "⏹ stop navigation <kbd>n</kbd>" : "🧭 start navigation <kbd>n</kbd>";
  $("btnNav").className = `btn ${on ? "navon" : "green"}`;
  $("btnNavHome").disabled = !on || !n.home || n.located === false;
  $("btnNavCancel").disabled = !on || !n.goal;
  const what = {
    off: "off · start a new map, or load a saved one below",
    starting: n.why || "waiting for the camera",
    mapping: n.why || "mapping as it moves · tap the map to send the rover there",
    planning: "finding a way", driving: st.drive.auto ? "driving itself to the goal" : "driving to the goal",
    blocked: n.why || "blocked", lost: n.why || "lost", waiting: n.why || "waiting",
    arrived: "arrived · tap the map for the next goal",
    locating: n.why || "finding itself on the map",
  }[n.st] || n.why || n.st;
  const note = nav.note && Date.now() - nav.note[1] < 4000 ? nav.note[0] : null;
  $("navWhat").textContent = note || what;
  $("navWhat").className = `v ellip ${note || n.st === "lost" || n.st === "blocked" ? "warn" : ""}`;
  if (on && n.track) {
    const tr = { visual: "vision", "imu+visual": "vision + IMU", imu: "IMU only (no features)", start: "vision" }[n.track] || n.track;
    $("navTrack").innerHTML = `${n.track === "imu" ? '<span class="warn">' : '<span class="ok">'}● ${tr}</span> ` +
      `<span class="dim">${n.inl} matched · ${n.ms} ms/frame` +
      // where the time between the camera's picture and the wheels goes
      `${n.lat ? ` · delay: camera → Jetson ${n.lat[0]} ms, waiting ${n.lat[1]} ms, tracking ${n.ms} ms` :
        n.age != null ? ` · frame ${n.age} ms old` : ""}` +
      `${n.resp ? `, command → wheels turning ${Math.round(n.resp[0] * 1000)} ms (${n.resp[1]}°/s at full)` : ""}` +
      `${n.compass && n.compass.st !== "off" ? ` · compass: ${n.compass.st}${n.compass.err != null && n.compass.st.startsWith("ok")
        ? ` (camera ${Math.abs(n.compass.err).toFixed(0)}° off)` : ""}` : ""}` +
      `${n.cam_h ? ` · camera ${(n.cam_h * 100).toFixed(0)} cm up` : ""}` +
      `${n.front != null && n.front < 1.5 ? ` · ${n.front.toFixed(2)} m clear ahead` : ""}</span>`;
  } else $("navTrack").innerHTML = '<span class="dim">–</span>';
  const lim = `<span class="dim"> · at most ${Math.round(st.drive.speed * 100)}% (Drive panel speed)</span>`;
  $("navGoal").innerHTML = (n.goal
    ? `(${n.goal[0].toFixed(1)}, ${n.goal[1].toFixed(1)}) m${n.d != null ? ` · <b>${n.d.toFixed(1)} m</b> to go` : ""}`
    : '<span class="dim">none: tap the map, or "go" below</span>') + lim;
  renderMaps(n, on);
  if (n.img != null && n.img !== nav.v && !nav.loading) loadNavMap(n.img);
  if (!on && n.img == null) { nav.img = null; nav.meta = null; nav.v = null; }
  $("navEmpty").classList.toggle("hidden", !!(nav.img || (on && n.pose)));
  $("navEmptyMsg").textContent = on ? "waiting for the first map…" : "navigation is off";
  $("navEmptySub").textContent = on ? (n.why || "the camera is starting") :
    "start it to map as the rover moves, then tap the map to send it somewhere";
  drawNav();
}

function drawNav() {
  const c = navCanvas, dpr = window.devicePixelRatio || 1;
  const W = Math.round(c.clientWidth * dpr), H = Math.round(c.clientHeight * dpr);
  if (!W || !H) return;
  if (c.width !== W || c.height !== H) { c.width = W; c.height = H; }
  const g = c.getContext("2d");
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.fillStyle = "#1b1e22";
  g.fillRect(0, 0, W, H);
  const n = (st && st.nav) || {};
  if (nav.follow && n.pose) { nav.cx = n.pose[0]; nav.cy = n.pose[1]; }
  const k = nav.scale * dpr, sc = nav.scale;
  nav.scale = k; // draw in device pixels
  const P = (x, y) => navWorldToPx(x, y, W, H);
  if (nav.img && nav.meta) {
    const m = nav.meta, [x0, y1] = P(m.x0, m.y0 + m.h * m.res);
    g.imageSmoothingEnabled = false;
    g.drawImage(nav.img, x0, y1, m.w * m.res * k, m.h * m.res * k);
  }
  // 1 m grid ticks for scale
  g.strokeStyle = "rgba(255,255,255,.06)";
  g.lineWidth = 1;
  const [wx0, wy1] = navPxToWorld(0, 0, W, H), [wx1, wy0] = navPxToWorld(W, H, W, H);
  const step = k < 15 ? 5 : 1;
  g.beginPath();
  for (let x = Math.ceil(wx0 / step) * step; x <= wx1; x += step) { const [px] = P(x, 0); g.moveTo(px, 0); g.lineTo(px, H); }
  for (let y = Math.ceil(wy0 / step) * step; y <= wy1; y += step) { const [, py] = P(0, y); g.moveTo(0, py); g.lineTo(W, py); }
  g.stroke();
  const line = (pts, col, w, dash) => {
    if (!pts || pts.length < 2) return;
    g.strokeStyle = col; g.lineWidth = w * dpr; g.setLineDash(dash ? dash.map((d) => d * dpr) : []);
    g.lineJoin = g.lineCap = "round";
    g.beginPath();
    pts.forEach(([x, y], i) => { const [px, py] = P(x, y); i ? g.lineTo(px, py) : g.moveTo(px, py); });
    g.stroke();
    g.setLineDash([]);
  };
  const dot = (pt, col, r) => {
    if (!pt) return;
    const [px, py] = P(pt[0], pt[1]);
    g.fillStyle = col; g.beginPath(); g.arc(px, py, r * dpr, 0, 2 * Math.PI); g.fill();
    g.strokeStyle = "#fff"; g.lineWidth = 2 * dpr; g.stroke();
  };
  line(n.trail, "rgba(230,60,50,.85)", 2);
  line(n.path, "#3caaff", 3, [6, 4]);
  dot(n.home, "#3cdc5a", 5);
  dot(n.goal, "#3caaff", 7);
  if (n.pose) { // the rover: its footprint (36 x 25 cm) and heading
    const [px, py] = P(n.pose[0], n.pose[1]);
    g.save();
    g.translate(px, py);
    g.rotate(-n.pose[2]);
    const L = 0.36 * k, Wd = 0.25 * k, m = Math.max(1, 16 * dpr / Math.max(L, 1));
    g.fillStyle = "#ff8a00"; g.strokeStyle = "#fff"; g.lineWidth = 2 * dpr;
    g.beginPath();
    g.rect(-L / 2 * m, -Wd / 2 * m, L * m, Wd * m);
    g.fill(); g.stroke();
    g.fillStyle = "#fff";
    g.beginPath(); g.moveTo(L / 2 * m + 4 * dpr, 0); g.lineTo(L / 2 * m - 6 * dpr, -6 * dpr); g.lineTo(L / 2 * m - 6 * dpr, 6 * dpr); g.fill();
    g.restore();
  }
  // scale bar
  const bar = step * k;
  g.fillStyle = "rgba(255,255,255,.8)";
  g.fillRect(W - bar - 14 * dpr, H - 14 * dpr, bar, 3 * dpr);
  g.font = `${11 * dpr}px ui-monospace, monospace`;
  g.fillText(`${step} m`, W - bar - 14 * dpr, H - 20 * dpr);
  nav.scale = sc;
}

function navZoom(f, px, py) {
  const dpr = window.devicePixelRatio || 1, W = navCanvas.clientWidth, H = navCanvas.clientHeight;
  if (px != null && !nav.follow) { // keep the point under the cursor still
    const [wx, wy] = navPxToWorld(px, py, W, H);
    nav.scale = Math.min(400, Math.max(3, nav.scale * f));
    const [wx2, wy2] = navPxToWorld(px, py, W, H);
    nav.cx += wx - wx2; nav.cy += wy - wy2;
  } else nav.scale = Math.min(400, Math.max(3, nav.scale * f));
  drawNav();
}
$("navZoomIn").onclick = () => navZoom(1.5);
$("navZoomOut").onclick = () => navZoom(1 / 1.5);
$("navFollow").onclick = () => { nav.follow = !nav.follow; $("navFollow").classList.toggle("on", nav.follow); drawNav(); };
navCanvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  const r = navCanvas.getBoundingClientRect();
  navZoom(e.deltaY < 0 ? 1.2 : 1 / 1.2, e.clientX - r.left, e.clientY - r.top);
}, { passive: false });
navCanvas.addEventListener("pointerdown", (e) => {
  navCanvas.setPointerCapture(e.pointerId);
  nav.drag = { x: e.clientX, y: e.clientY, cx: nav.cx, cy: nav.cy, moved: false };
});
navCanvas.addEventListener("pointermove", (e) => {
  const d = nav.drag;
  if (!d) return;
  const dx = e.clientX - d.x, dy = e.clientY - d.y;
  if (!d.moved && Math.hypot(dx, dy) < 6) return;
  if (!d.moved) { d.moved = true; nav.follow = false; $("navFollow").classList.remove("on"); }
  nav.cx = d.cx - dx / nav.scale;
  nav.cy = d.cy + dy / nav.scale;
  drawNav();
});
navCanvas.addEventListener("pointerup", (e) => {
  const d = nav.drag;
  nav.drag = null;
  if (!d || d.moved || !st || !st.nav || !st.nav.on) return;
  if (st.nav.located === false) {
    nav.note = ["not on the map yet: let it look around somewhere it has been, or press 📍 at the start", Date.now()];
    renderNav();
    return;
  }
  const r = navCanvas.getBoundingClientRect();
  const [x, y] = navPxToWorld(e.clientX - r.left, e.clientY - r.top, r.width, r.height);
  cmd("nav", { op: "goal", x: Math.round(x * 100) / 100, y: Math.round(y * 100) / 100 });
});
navCanvas.addEventListener("pointercancel", () => { nav.drag = null; });
window.addEventListener("resize", drawNav);
$("btnNav").onclick = () => cmd("nav", "toggle");
$("btnNavHome").onclick = () => cmd("nav", "home");

// ---- saved maps
const maps = { seq: null, list: [], busy: false };
function fmtAgo(t) {
  const s = Date.now() / 1000 - t;
  if (s < 90) return "just now";
  if (s < 5400) return `${Math.round(s / 60)} min ago`;
  if (s < 129600) return `${Math.round(s / 3600)} h ago`;
  return new Date(t * 1000).toLocaleDateString();
}
async function loadMapList() {
  maps.busy = true;
  try {
    const r = await fetch("/api/maps", { cache: "no-store" });
    const j = await r.json();
    maps.list = j.maps || [];
    const sel = $("navMapSel"), keep = sel.value;
    const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
    sel.innerHTML = maps.list.length
      ? maps.list.map((m) => `<option value="${esc(m.path)}">${esc(m.name)} · ${(m.size / 1e6).toFixed(1)} MB · ` +
          `${fmtAgo(m.saved)}${m.dir ? ` · in ${esc(m.dir)}` : ""}</option>`).join("")
      : `<option value="">no saved maps (looked in ${esc(j.dir || "~/ugv_maps")})</option>`;
    sel.title = `maps saved in ${j.dir || "~/ugv_maps"}` + (maps.list.some((m) => m.dir) ? ", and others found elsewhere" : "");
    if (keep && maps.list.some((m) => m.path === keep)) sel.value = keep;
  } catch (e) { /* next state tries again */ maps.seq = null; }
  maps.busy = false;
}
function renderMaps(n, on) {
  if (st.maps_seq !== maps.seq && !maps.busy) { maps.seq = st.maps_seq; loadMapList(); }
  const name = n.map_name;
  const corrTxt = n.corr ? ` (last ${n.corr[0].toFixed(0)} cm, ${n.corr[1].toFixed(1)}°)` : "";
  const fixAge = n.fix_age == null ? "" : n.fix_age < 2 ? '<span class="ok">● on the map</span> · '
    : `<span class="warn">● no match with the map for ${Math.round(n.fix_age)} s (off the mapped part?)</span> · `;
  $("navMapName").innerHTML = !on ? '<span class="dim">load a saved one, or start a new one</span>'
    : `${name ? `<b>${name}</b>` : "new map"}${n.fixed ? " 🔒" : ""} · ` + (n.located === false
      ? '<span class="warn">finding where it is on it…</span>'
      : n.fixed ? `${fixAge}<span class="dim">fixed: only finds itself on it · ${n.fixes} drift fixes${corrTxt}</span>`
      : `<span class="dim">${n.fixes ? `${n.fixes} drift fixes${corrTxt} · ` : ""}${n.saved
        ? `saved ${fmtAgo(n.saved)}, press 💾 again to keep what's new` : "not saved until you press 💾"}</span>`);
  $("btnMapFix").innerHTML = n.fixed ? "🔓 map again" : "🔒 fix map";
  $("btnMapFix").disabled = !on || !n.map;
  $("btnMapLoad").disabled = !maps.list.length;
  $("btnMapSave").disabled = !on || n.located === false;
  $("btnMapHere").classList.toggle("hidden", !(on && n.located === false));
}
$("btnMapLoad").onclick = () => {
  const path = $("navMapSel").value;
  const m = maps.list.find((x) => x.path === path);
  if (!m) return;
  const name = m.name;
  if (st.nav && st.nav.on && !confirm(`Load "${name}"? The map it has now is kept only if you saved it.`)) return;
  cmd("nav", { op: "load", name, path });
};
$("btnMapSave").onclick = () => {
  const n = st.nav || {};
  const d = new Date(), p = (v) => String(v).padStart(2, "0");
  const def = n.map_name && n.map_name !== "last-session" ? n.map_name
    : `map-${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}-${p(d.getHours())}${p(d.getMinutes())}`;
  const name = prompt("Save the map as (letters, digits, - and _):", def);
  if (name) cmd("nav", { op: "save", name });
};
$("btnMapHere").onclick = () => cmd("nav", "here");
$("btnMapFix").onclick = () => cmd("nav", { op: "fix", on: !(st.nav && st.nav.fixed) });
$("navGotoForm").onsubmit = (e) => {
  e.preventDefault();
  const x = parseFloat($("navAhead").value) || 0, y = parseFloat($("navLeft").value) || 0;
  if (!x && !y) return;
  const n = st.nav || {};
  if (!n.on) { nav.note = ["start navigation first", Date.now()]; renderNav(); return; }
  if (n.located === false) { nav.note = ["not on the map yet", Date.now()]; renderNav(); return; }
  cmd("nav", { op: "goto", x, y });
};
$("btnNavCancel").onclick = () => cmd("nav", "clear");

// click (or tap) a Drive gauge to set it: the left end is 5 %, the right end 100 %
for (const [id, name] of [["speedGauge", "speed"], ["turnGauge", "turn_speed"]]) {
  $(id).addEventListener("click", (e) => {
    const r = e.currentTarget.getBoundingClientRect();
    const f = Math.max(0.05, Math.min(1, Math.ceil(((e.clientX - r.left) / r.width) * 20) / 20));
    cmd(name, f);
  });
}
