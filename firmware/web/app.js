/* Tink rover control: talks to the firmware over a WebSocket (Wi-Fi) or Web Serial (USB cable).
   Both carry the same newline-delimited JSON protocol, documented in firmware/README.md. */
'use strict';

const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const fx = (v, dp = 2) => (v == null || Number.isNaN(v) ? '--' : Number(v).toFixed(dp));
const pct = (v) => Math.round((v || 0) * 100);

const S = {
  link: null, kind: '', connected: false, everConnected: false,
  info: null, cfg: null, tel: null, lastTel: 0,
  rtt: null, pingId: 0, pingAt: 0,
  page: 'drive', tareYaw: Number(localStorage.getItem('tink.tare') || 0),
};

const MOTOR_WHERE = ['connector J1', 'connector J2', 'connector J3', 'connector J4'];
const POS_NAME = ['Front left', 'Front right', 'Rear left', 'Rear right'];
const POS_SHORT = ['FL', 'FR', 'RL', 'RR'];
// Which motor sits at each wheel (index = position). Falls back to M1..M4 in order while two motors share a wheel.
let wheelMotor = [0, 1, 2, 3];
function motorPositions() { return (S.cfg && S.cfg.mot && S.cfg.mot.pos) || [0, 1, 2, 3]; }
const ST = ['off', 'idle', 'run', 'open', 'fault', 'probe'];
const ST_TEXT = { off: 'off', idle: 'idle', run: 'running', open: 'no load', fault: 'fault', probe: 'probing' };
const SRC_TEXT = { any: 'anyone', web: 'web page', usb: 'USB serial', uart: 'UART (J6)', can: 'CAN (J6)', i2c: 'I2C (J6)', http: 'HTTP', button: 'BOOT button', '': 'nobody' };
const I2C_NAMES = { 0x28: 'BNO055 IMU', 0x29: 'BNO055 IMU' };
for (let a = 0x40; a <= 0x4f; a++) I2C_NAMES[a] = 'INA226 power';

/* ================================================================ transport */
class WsLink {
  constructor(host, h) { this.host = host; this.h = h; this.closed = false; this.retry = null; }
  open() {
    clearTimeout(this.retry);
    let ws;
    // wss when this page came over https from the same server (the mock rover hosted online); the rover itself is plain ws
    const secure = location.protocol === 'https:' && this.host === location.host;
    try { ws = new WebSocket(`${secure ? 'wss' : 'ws'}://${this.host}/ws`); } catch (e) { this.h.state('fail', e.message); return; }
    this.ws = ws;
    const t = setTimeout(() => { if (ws.readyState !== 1) ws.close(); }, 6000);
    ws.onopen = () => { clearTimeout(t); this.h.state('open'); };
    ws.onmessage = (e) => { try { this.h.msg(JSON.parse(e.data)); } catch { this.h.text(String(e.data)); } };
    ws.onclose = () => {
      clearTimeout(t);
      if (this.closed) return;
      this.h.state('lost');
      this.retry = setTimeout(() => this.open(), 1500);
    };
  }
  send(o) { if (this.ws && this.ws.readyState === 1) this.ws.send(JSON.stringify(o)); }
  close() { this.closed = true; clearTimeout(this.retry); if (this.ws) this.ws.close(); }
  get label() { return this.host; }
}

class SerialLink {
  constructor(h) { this.h = h; this.closed = false; this.q = Promise.resolve(); this.enc = new TextEncoder(); }
  async open() {
    this.port = await navigator.serial.requestPort();
    await this.port.open({ baudRate: 115200, bufferSize: 65536 });
    this.writer = this.port.writable.getWriter();
    this.h.state('open');
    this.readLoop();
  }
  async readLoop() {
    const dec = new TextDecoder();
    let buf = '';
    try {
      this.reader = this.port.readable.getReader();
      for (;;) {
        const { value, done } = await this.reader.read();
        if (done) break;
        buf += dec.decode(value, { stream: true });
        let i;
        while ((i = buf.indexOf('\n')) >= 0) {
          const line = buf.slice(0, i).replace(/\r$/, '');
          buf = buf.slice(i + 1);
          if (!line) continue;
          if (line[0] === '{') { try { this.h.msg(JSON.parse(line)); continue; } catch { /* fall through */ } }
          this.h.text(line);
        }
        if (buf.length > 65536) buf = '';
      }
    } catch (e) { /* unplugged */ }
    if (!this.closed) this.h.state('lost', 'The USB cable was disconnected');
  }
  send(o) {
    if (!this.writer) return;
    const data = this.enc.encode(JSON.stringify(o) + '\n');
    this.q = this.q.then(() => this.writer.write(data)).catch(() => {});
  }
  async close() {
    this.closed = true;
    try { await this.reader?.cancel(); } catch {}
    try { this.reader?.releaseLock(); } catch {}
    try { this.writer?.releaseLock(); } catch {}
    try { await this.port?.close(); } catch {}
  }
  get label() { return 'USB cable'; }
}

/* A pretend rover that runs in the browser ("Try the demo" on the connect panel). It answers the same protocol as
   the firmware with made-up values, so the interface can be explored with no hardware and no server. */
class MockLink {
  constructor(h) {
    this.h = h; this.t0 = performance.now(); this.timer = null; this.hz = 20;
    this.cfg = {
      name: 'UGV',
      wifi: { nets: [{ ssid: 'HomeHub', lock: true }], ap_ssid: 'Tink', ap_lock: false, timeout: 12 },
      ctrl: { src: 'any', timeout: 500, max: 1, ramp: 4, turn: 0.7 },
      mot: { freq: 20000, inv: [false, false, false, false], pos: [0, 1, 2, 3], en: [true, true, true, true], apv: 28.9, trip: 25, fault_v: 1.3, deadband: 0.02, min_duty: 0.15 },
      port: { mode: 'uart', baud: 115200, can_kbps: 500, i2c_addr: 66, can_cmd: 256, can_tel: 384, tel_hz: 10 },
      io35: 'off',
      imu: { en: true, rot: 0, z: 1 },
      pwr: { en: true, addr: 64, shunt: 0.1, vmin: 9.9, vmax: 12.6 },
      led: { n: [16, 16], br: 60, fx: 'status', color: '#ff8a00', eyeRev: false, eyeMirror: false },
    };
    this.st = { arm: false, es: false, why: '', target: [0, 0, 0, 0], duty: [0, 0, 0, 0], last: 0, src: '', io: 0, wh: 0 };
    this.scripts = { lights: '', sensors: '' };
    this.up = { lights: '', sensors: '' };
    this.scr = { lights: 'stop', sensors: 'stop' };
    this.decl = { ver: 1, ui: [], sensors: [] };
  }
  get label() { return 'demo rover'; }
  open() {
    setTimeout(() => this.h.state('open'), 150);
    this.timer = setInterval(() => this.tick(), 50);
  }
  close() { clearInterval(this.timer); }
  reply(o) { setTimeout(() => this.h.msg(JSON.parse(JSON.stringify(o))), 15); }
  now() { return (performance.now() - this.t0) / 1000; }

  tick() {
    const c = this.cfg, s = this.st, dt = 0.05;
    if (s.arm && performance.now() - s.last > c.ctrl.timeout) s.target = [0, 0, 0, 0];
    for (let i = 0; i < 4; i++) {
      const cmd = s.arm && c.mot.en[i] ? s.target[i] : 0;
      const lo = Math.min(c.mot.min_duty, c.ctrl.max);
      const tgt = Math.abs(cmd) >= c.mot.deadband ? Math.sign(cmd) * (lo + Math.abs(cmd) * (c.ctrl.max - lo)) : 0;
      const d = s.duty[i], step = c.ctrl.ramp * dt;
      s.duty[i] = d < tgt ? Math.min(d + step, tgt) : Math.max(d - step, tgt);
    }
    if (this.hz) {
      const tel = this.tel();
      const j = this.jet || { rec: false, pend: false };
      tel.host = { rec: j.rec, pend: j.pend, secs: j.rec ? Math.floor((performance.now() - j.t0) / 1000) : 0,
        cam: j.rec || j.pend || j.nav ? (j.pend ? 'start' : 'on') : 'rest', depth: true, msg: 'pretend Jetson', age: 120,
        nav: j.nav ? { st: j.nav, ...(j.nav === 'driving' ? { d: Math.max(0, j.d - (performance.now() - j.navT) / 2500) } : {}) } : { st: 'off' } };
      if (j.nav === 'driving' && tel.host.nav.d <= 0.25) j.nav = 'arrived';
      this.h.msg(tel);
    }
  }

  tel() {
    const t = this.now(), s = this.st, c = this.cfg;
    const l = (s.duty[0] + s.duty[2]) / 2, r = (s.duty[1] + s.duty[3]) / 2;
    this.yaw = (this.yaw || 0) + (l - r) * 0.08 + 0.004;
    const yaw = this.yaw, roll = Math.sin(t * 0.9) * 0.05 + (l - r) * 0.08, pitch = Math.sin(t * 0.6) * 0.04 - (l + r) * 0.05;
    const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2), cr = Math.cos(roll / 2), sr = Math.sin(roll / 2), cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
    const q = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
    const amps = s.duty.map((d) => Math.abs(d) * 6 + Math.random() * 0.08);
    const st = s.duty.map((d, i) => (!c.mot.en[i] ? 0 : Math.abs(d) > 0.02 ? 2 : 1));
    const a = amps.reduce((x, y) => x + y, 0) + 0.35, v = 11.8 - a * 0.03 + Math.sin(t) * 0.02;
    s.wh += v * a * 0.05 / 3600;
    const r2 = (x) => Math.round(x * 100) / 100, r1 = (x) => Math.round(x * 10) / 10;
    const deg = (x) => (x * 180) / Math.PI;
    return {
      t: 'tel', up: Math.round(t * 1000), arm: s.arm, es: s.es, why: s.why,
      fs: s.arm && performance.now() - s.last > c.ctrl.timeout, src: performance.now() - s.last < 2000 ? s.src : '', lock: c.ctrl.src,
      m: { t: s.target.map(r2), d: s.duty.map(r2), a: amps.map(r2), v: amps.map((x) => Math.round((x / c.mot.apv) * 1000) / 1000), s: st },
      imu: {
        ok: true, q: q.map((x) => Math.round(x * 10000) / 10000), e: [r1(((deg(yaw) % 360) + 360) % 360), r1(deg(roll)), r1(deg(pitch))],
        g: [r1(Math.cos(t * 0.9) * 3), r1(Math.cos(t * 0.6) * 2), r1((l - r) * 90)], a: [0.1, 0.2, 9.8],
        l: [0, 0, 0].map(() => r2((Math.random() - 0.5) * 0.3)), m: [r1(22 * Math.cos(yaw)), r1(-22 * Math.sin(yaw)), -40.2],
        cal: [3, 3, 2, 3], tc: 31, hz: 50, addr: 40, cs: true,
      },
      pw: { ok: true, v: r2(v), a: r2(a), w: r1(v * a), wh: r2(s.wh), ah: Math.round((s.wh / 11.7) * 1000) / 1000, pct: Math.round(clamp((v - c.pwr.vmin) / (c.pwr.vmax - c.pwr.vmin), 0, 1) * 100) },
      net: { state: 'online', ssid: 'HomeHub', ip: '192.168.1.42', rssi: -58, host: `${c.name}.local` },
      port: { mode: c.port.mode, st: c.port.mode === 'off' ? 'off' : `${c.port.mode.toUpperCase()} (demo)`, rx: 0, tx: 0, err: 0 },
      io: c.io35 === 'off' ? -1 : s.io,
      scr: {
        l: { st: this.scr.lights, us: 310, mem: 9000 }, s: { st: this.scr.sensors, us: 900, mem: 7000 }, ver: this.decl.ver,
        v: this.decl.sensors.map((_, i) => r2(50 + 40 * Math.sin(t / 3 + i))),
      },
      sys: { heap: 201344, hz: 998, gap: 3, ct: 41.5, ws: 1, ctl: { hz: 1000, max: 140, gap: 1060 } },
    };
  }

  parseDecl() {
    const ui = [], sensors = [];
    const args = (x) => x.split(',').map((a) => a.trim().replace(/^"|"$/g, ''));
    if (this.scr.lights === 'run') {
      for (const m of this.scripts.lights.matchAll(/ui\.(slider|color|toggle|button)\(([^)]*)\)/g)) {
        const a = args(m[2]), u = { id: a[0], label: a[1] || a[0], type: m[1] };
        if (m[1] === 'slider') { const lo = +a[2] || 0, hi = +a[3] || 1; Object.assign(u, { min: lo, max: hi, v: a[4] != null ? +a[4] : lo, step: a[5] != null ? +a[5] : (hi - lo) / 100 }); }
        if (m[1] === 'color') u.v = a[2] || '#ffffff';
        if (m[1] === 'toggle') u.v = a[2] === 'true';
        ui.push(u);
      }
    }
    if (this.scr.sensors === 'run') {
      for (const m of this.scripts.sensors.matchAll(/sensor\.add\(([^\n]*)\)/g)) {
        const a = m[1].split(/,(?![^{]*})/).map((x) => x.trim().replace(/^"|"$/g, ''));
        const o = { id: a[0], label: a[1] || a[0], unit: a[2] || '', dp: 1 };
        [['min', 'min'], ['max', 'max'], ['warn_below', 'lo'], ['warn_above', 'hi'], ['decimals', 'dp']].forEach(([k, key]) => {
          const mm = new RegExp(`${k}\\s*=\\s*(-?[\\d.]+)`).exec(a[3] || '');
          if (mm) o[key] = +mm[1];
        });
        sensors.push(o);
      }
    }
    this.decl = { ver: this.decl.ver + 1, ui, sensors };
    this.reply({ t: 'script_ui', ...this.decl });
  }

  send(m) {
    const s = this.st, c = this.cfg, ack = (ok, msg) => this.reply({ t: 'ack', of: m.t, ok, msg });
    const merge = (dst, src) => Object.entries(src).forEach(([k, v]) => {
      if (k === 'ap_pass') dst.ap_lock = !!v;
      else if (v && typeof v === 'object' && !Array.isArray(v) && dst[k]) merge(dst[k], v);
      else dst[k] = v;
    });
    switch (m.t) {
      case 'hello':
        this.hz = m.stream ?? 20;
        this.reply({ t: 'info', fw: 'demo', board: 'Pretend rover (runs in your browser)', chip: 'none', rev: 0, mac: '00:00:00:00:00:00', flash: 4194304, built: 'demo', link: 'web', cfg: c });
        this.reply({ t: 'script_ui', ...this.decl });
        this.reply({ t: 'log', l: 'i', ms: 0, msg: 'This is a demo: a pretend rover in your browser. Nothing here moves a real robot.' });
        break;
      case 'ping': this.reply({ t: 'pong', id: m.id }); break;
      case 'rec': { // a pretend Jetson: the camera takes 2 s to start, like the real one
        const j = this.jet || (this.jet = { rec: false, pend: false, t0: 0 });
        if (j.rec) Object.assign(j, { rec: false, pend: false });
        else if (j.pend) j.pend = false;
        else { j.pend = true; setTimeout(() => { if (j.pend) Object.assign(j, { pend: false, rec: true, t0: performance.now() }); }, 2000); }
        ack(true);
        break;
      }
      case 'nav': { // a pretend Jetson's navigation: starts mapping after a moment; goals "drive" at 0.4 m/s
        const j = this.jet || (this.jet = { rec: false, pend: false, t0: 0 });
        const v = m.v || 'toggle';
        if (v === 'stop' || (v === 'toggle' && j.nav)) j.nav = null;
        else if (v === 'start' || v === 'toggle') { j.nav = 'starting'; setTimeout(() => { if (j.nav === 'starting') j.nav = 'mapping'; }, 1500); }
        else if (!j.nav) { ack(false, 'navigation is off'); break; }
        else if (v === 'clear') j.nav = 'mapping';
        else if (v === 'home' || v === 'goto') Object.assign(j, { nav: 'driving', d: v === 'home' ? 6 : Math.hypot(m.x || 0, m.y || 0), navT: performance.now() });
        ack(true);
        break;
      }
      case 'arm': Object.assign(s, { arm: true, es: false, why: '', last: performance.now() }); break;
      case 'disarm': s.arm = false; break;
      case 'stop': s.target = [0, 0, 0, 0]; break;
      case 'estop': Object.assign(s, { arm: false, es: true, why: 'Stop pressed (web)', target: [0, 0, 0, 0] }); break;
      case 'drive': case 'tank': case 'motors': {
        s.last = performance.now(); s.src = 'web';
        if (m.t === 'motors') { s.target = [...(m.d || [0, 0, 0, 0])]; break; }
        let l, r;
        if (m.t === 'drive') { const y = m.y || 0, x = (m.x || 0) * c.ctrl.turn; l = y + x; r = y - x; } else { l = m.l || 0; r = m.r || 0; }
        s.target = c.mot.pos.map((p, i) => clamp((p & 1 ? r : l) * (c.mot.inv[i] ? -1 : 1), -1, 1));
        break;
      }
      case 'cfg':
        if (m.set) { merge(c, m.set); this.reply({ t: 'cfg', cfg: c }); } else this.reply({ t: 'cfg', cfg: c });
        break;
      case 'probe': setTimeout(() => this.reply({ t: 'probe', m: m.m, ok: true, amps: 1.3 }), 350); break;
      case 'wifi_scan': setTimeout(() => this.reply({ t: 'wifi_scan', nets: [{ ssid: 'HomeHub', rssi: -52, ch: 6, lock: true, saved: true }, { ssid: 'Makerspace', rssi: -64, ch: 11, lock: true, saved: false }] }), 1000); break;
      case 'i2c_scan': setTimeout(() => this.reply({ t: 'i2c_scan', found: [0x28, 0x40] }), 300); break;
      case 'io': s.io = m.v ? 1 : 0; break;
      case 'imu': ack(true, m.op); break;
      case 'cli': this.reply({ t: 'cli', out: m.line === 'help' ? 'This is the demo rover; the real one answers here.' : `(demo) ${m.line}` }); break;
      case 'script': {
        const w = m.w;
        if (!this.scripts[w] && this.scripts[w] !== '') return ack(false, 'w must be lights or sensors');
        if (m.op === 'put') {
          if (!m.part) this.up[w] = '';
          this.up[w] += m.src || '';
          if (!m.last) break;
          this.scripts[w] = this.up[w]; this.scr[w] = 'run';
          this.parseDecl();
          ack(true, `${w} script saved and started (demo: the code isn't run)`);
        } else if (m.op === 'get') this.reply({ t: 'script_src', w, part: 0, last: true, src: this.scripts[w] });
        else if (m.op === 'run' || m.op === 'stop') {
          this.scr[w] = m.op === 'run' && this.scripts[w] ? 'run' : 'stop';
          this.parseDecl(); ack(true, `${m.op} ${w}`);
        }
        break;
      }
      case 'ui': { const u = this.decl.ui.find((x) => x.id === m.id); if (u && u.type !== 'button') u.v = m.v; break; }
      case 'script_ui': this.reply({ t: 'script_ui', ...this.decl }); break;
      case 'reboot': case 'factory': ack(true, 'The demo rover cannot restart'); break;
      case 'wifi_connect': case 'wifi_forget': case 'ap': case 'can_send': ack(false, 'Not available in the demo'); break;
    }
  }
}

const handlers = {
  state(s, why) {
    if (s === 'open') {
      S.connected = true;
      send({ t: 'hello', stream: 20 });
      setChip('wait', 'Talking to the rover...');
    } else if (s === 'lost') {
      S.connected = false;
      setChip('wait', S.kind === 'ws' ? `Reconnecting to ${S.link.label}...` : (why || 'Disconnected'));
      if (S.kind === 'serial') showConnect(why || 'The USB connection closed.');
      else if (!S.everConnected) connStatus(`Could not reach ${S.link.label}. Check that you are on the same network as the rover, or use 192.168.4.1 on its "Tink" hotspot.`, true);
    } else if (s === 'fail') {
      connStatus(why, true);
    }
  },
  msg: onMessage,
  text(line) { logLine('i', line); },
};

function send(o) { if (S.link) S.link.send(o); }

async function connectWs(host) {
  host = host.trim().replace(/^wss?:\/\//, '').replace(/^https?:\/\//, '').replace(/\/.*$/, '');
  if (!host) return;
  localStorage.setItem('tink.host', host);
  if (location.protocol === 'https:' && host !== location.host) {
    // An https page may not open the rover's plain ws:// link, but the rover serves this same interface itself.
    connStatus(`Opening the rover's own page at http://${host} ...`);
    location.href = `http://${host}/`;
    return;
  }
  if (S.link) S.link.close();
  S.kind = 'ws'; S.everConnected = false;
  S.link = new WsLink(host, handlers);
  connStatus(`Connecting to ${host}...`);
  setChip('wait', `Connecting to ${host}...`);
  S.link.open();
}

function connectDemo() {
  if (S.link) S.link.close();
  S.kind = 'mock'; S.everConnected = false;
  S.link = new MockLink(handlers);
  connStatus('Starting the demo...');
  S.link.open();
}

async function connectSerial() {
  try {
    const link = new SerialLink(handlers);
    connStatus('Choose the rover in the browser\'s list...');
    if (S.link) S.link.close();
    S.kind = 'serial'; S.everConnected = false;
    S.link = link;
    await link.open();
  } catch (e) {
    connStatus(e.name === 'NotFoundError' ? 'No port chosen.' : `Could not open the port: ${e.message}`, true);
  }
}

/* ================================================================ messages */
function onMessage(m) {
  switch (m.t) {
    case 'info':
      S.info = m; S.cfg = m.cfg;
      S.everConnected = true;
      hideConnect();
      applyInfo(); applyCfg();
      code.onConnect();
      toast(S.kind === 'mock' ? 'Demo started: a pretend rover in your browser' : `Connected over ${S.kind === 'ws' ? 'Wi-Fi' : 'USB'}`);
      $('#demoBanner').hidden = S.kind !== 'mock';
      break;
    case 'cfg': S.cfg = m.cfg; applyCfg(); break;
    case 'tel': S.tel = m; S.lastTel = performance.now(); onTelemetry(m); break;
    case 'log': logLine(m.l, m.msg, m.ms); if (m.l === 'w' || m.l === 'e') toast(m.msg, m.l); break;
    case 'ack':
      if (m.of === 'script') { code.onAck(m); break; }
      if (!m.ok) toast(m.msg || `${m.of} failed`, 'e');
      else if (m.msg && ['wifi_connect', 'ap', 'reboot', 'factory', 'imu', 'can_send'].includes(m.of)) toast(m.msg);
      break;
    case 'pong': if (m.id === S.pingId) S.rtt = performance.now() - S.pingAt; break;
    case 'wifi_scan': renderScan(m.nets || []); break;
    case 'i2c_scan': renderI2c(m.found || []); break;
    case 'probe':
      toast(m.ok ? `M${m.m + 1} is connected (${fx(m.amps)} A on a short pulse)` : `M${m.m + 1}: no current. Check the driver cable and motor wires.`, m.ok ? 'i' : 'w');
      break;
    case 'can': (m.f || []).forEach(canFrame); break;
    case 'cli': (m.out || '').split('\n').forEach((l) => logLine('i', l)); break;
    case 'script_ui': code.onDecl(m); break;
    case 'script_src': code.onSrc(m); break;
  }
}

setInterval(() => {
  if (!S.connected) return;
  S.pingId++; S.pingAt = performance.now();
  send({ t: 'ping', id: S.pingId });
  const stale = performance.now() - S.lastTel > 2500;
  if (S.everConnected) setChip(stale ? 'wait' : 'on', chipText(stale));
}, 2000);

function chipText(stale) {
  const where = S.kind === 'ws' ? S.link.label : S.kind === 'mock' ? 'Demo (pretend rover)' : 'USB cable';
  if (stale) return `${where}: no data`;
  return `${where}${S.rtt != null ? `  ${Math.round(S.rtt)} ms` : ''}`;
}

/* ================================================================ connect dialog */
function showConnect(msg) {
  $('#connect').classList.remove('gone');
  if (msg) connStatus(msg, true);
}
function hideConnect() { $('#connect').classList.add('gone'); connStatus(''); }
function connStatus(t, err) { const e = $('#connStatus'); e.textContent = t || ''; e.classList.toggle('err', !!err); }
function setChip(cls, text) {
  const c = $('#linkChip');
  c.classList.toggle('on', cls === 'on');
  c.classList.toggle('wait', cls === 'wait');
  c.classList.toggle('demo', S.kind === 'mock');
  $('#linkText').textContent = text;
}

function initConnect() {
  $('#hostIn').value = localStorage.getItem('tink.host') || 'ugv.local';
  $('#wsForm').addEventListener('submit', (e) => { e.preventDefault(); connectWs($('#hostIn').value); });
  const sb = $('#serialBtn'), why = $('#serialWhy');
  if (!('serial' in navigator)) {
    sb.disabled = true; why.hidden = false;
    why.textContent = 'USB needs Chrome or Edge on a desktop computer.';
  } else if (!window.isSecureContext) {
    sb.disabled = true; why.hidden = false;
    why.textContent = 'Browsers allow USB only on pages opened from a file or localhost. Open firmware/web/index.html from the repository instead.';
  }
  sb.addEventListener('click', connectSerial);
  $('#demoBtn').addEventListener('click', connectDemo);
  $('#demoReal').addEventListener('click', () => { showConnect(); connStatus(''); });
  if (location.protocol === 'https:') {
    $('#wsBtn').textContent = "Open the rover's page";
    $('#wsNote').innerHTML = "This page is on the internet (https), so it can't talk to the rover directly. This opens the rover's own page, which is this same interface. Your device must be on the rover's Wi-Fi.";
  }
  $('#linkChip').addEventListener('click', () => {
    showConnect();
    connStatus(S.connected ? `Connected ${S.kind === 'mock' ? 'to the demo' : `over ${S.kind === 'ws' ? 'Wi-Fi' : 'USB'}`}. Pick another way to connect, or press Esc to keep it.` : '');
  });
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && S.everConnected) hideConnect(); });

  // ?rover=<address> connects there straight away (used by the mock rover and the Docker setup).
  const want = new URLSearchParams(location.search).get('rover');
  if (want) {
    $('#hostIn').value = want;
    $('#connLede').textContent = `Connecting to ${want}...`;
    connectWs(want);
    return;
  }
  if (new URLSearchParams(location.search).has('demo')) { connectDemo(); return; }
  // Served by the rover itself: connect straight back to it. Only the rover answers /api/state with telemetry, so a
  // page hosted anywhere else (a web host, the Docker ui image, the mock server) shows the connect panel instead.
  const h = location.host;
  if (location.protocol === 'http:' && h) {
    fetch('/api/state', { cache: 'no-store' }).then((r) => (r.ok ? r.json() : null)).then((j) => {
      if (!j || j.t !== 'tel' || S.link) return;
      $('#hostIn').value = h;
      $('#connLede').textContent = 'Connecting to the rover that served this page...';
      connectWs(h);
    }).catch(() => {});
  }
}

/* ================================================================ arm / stop */
function initSafety() {
  const btn = $('#armBtn');
  let timer = null;
  const start = (e) => {
    if (e.type === 'keydown' && (e.repeat || (e.key !== 'Enter' && e.key !== ' '))) return;
    e.preventDefault();
    if (!S.connected) return;
    if (S.tel && S.tel.arm) { send({ t: 'disarm' }); return; }
    btn.classList.add('holding');
    timer = setTimeout(() => { btn.classList.remove('holding'); timer = null; send({ t: 'arm' }); }, 700);
  };
  const cancel = () => { if (timer) clearTimeout(timer); timer = null; btn.classList.remove('holding'); };
  btn.addEventListener('pointerdown', start);
  btn.addEventListener('keydown', start);
  ['pointerup', 'pointerleave', 'pointercancel', 'keyup', 'blur'].forEach((ev) => btn.addEventListener(ev, cancel));
  btn.addEventListener('contextmenu', (e) => e.preventDefault());

  $('#stopBtn').addEventListener('click', estop);
  $('#jetBtn').addEventListener('click', () => {
    const h = S.tel && S.tel.host;
    if (!h) return toast('No recorder: is teleop_web.py running on the Jetson?', 'e');
    send({ t: 'rec', v: 'toggle' });
  });
  $('#navBtn').addEventListener('click', () => {
    const h = S.tel && S.tel.host;
    if (!h) return toast('No Jetson: is teleop_web.py running?', 'e');
    send({ t: 'nav', v: 'toggle' });
  });
  document.addEventListener('keydown', (e) => {
    if (e.code === 'Space' && !isTyping(e.target) && e.target.id !== 'armBtn') { e.preventDefault(); estop(); }
  });
}
function estop() { send({ t: 'estop' }); drive.release(); }
function isTyping(el) { return el && (el.tagName === 'INPUT' || el.tagName === 'SELECT' || el.tagName === 'TEXTAREA') && el.type !== 'range' && el.type !== 'checkbox'; }

/* ================================================================ pages */
function initNav() {
  const go = () => {
    let p = (location.hash || '#drive').slice(1);
    // old page names open the matching part of Setup
    const OLD = { overview: 'status', sensors: 'sensors', motors: 'motors', ports: 'ports', network: 'network', system: 'system' };
    if (OLD[p] && !$(`#page-${p}`)) {
      const sect = $(`#sect-${p}`);
      if (sect) { sect.open = true; history.replaceState(null, '', '#setup'); p = 'setup'; setTimeout(() => sect.scrollIntoView({ block: 'start' }), 0); }
      else { history.replaceState(null, '', `#${OLD[p]}`); p = OLD[p]; }
    }
    const page = $(`#page-${p}`) ? p : 'drive';
    S.page = page;
    $$('.page').forEach((s) => s.classList.toggle('on', s.id === `page-${page}`));
    $$('.rail a').forEach((a) => a.classList.toggle('on', a.dataset.page === page));
    document.title = `${$(`#page-${page}`).dataset.title} | Tink`;
    if (page !== 'drive') drive.release();
    if (page === 'code') code.state();
    requestAnimationFrame(() => views.forEach((v) => v.resize()));
    if (S.tel) onTelemetry(S.tel);
  };
  window.addEventListener('hashchange', go);
  go();
}

/* ================================================================ settings binding */
const getPath = (o, p) => p.split('.').reduce((a, k) => (a == null ? undefined : a[k]), o);
function patchFor(path, value) {
  // arrays are sent whole: {"mot":{"inv":[...]}}
  const keys = path.split('.');
  const out = {};
  let o = out, src = S.cfg;
  for (let i = 0; i < keys.length; i++) {
    const k = keys[i], last = i === keys.length - 1, nextIsIdx = !last && /^\d+$/.test(keys[i + 1]);
    if (nextIsIdx) {
      const arr = [...((src && src[k]) || [])];
      arr[Number(keys[i + 1])] = value;
      o[k] = arr;
      return out;
    }
    if (last) o[k] = value;
    else { o[k] = {}; o = o[k]; src = src ? src[k] : undefined; }
  }
  return out;
}
function setCfg(path, value) { send({ t: 'cfg', set: patchFor(path, value) }); }

function parseVal(el, raw) {
  const t = el.dataset.type;
  if (t === 'int') return parseInt(raw, 10);
  if (t === 'hex') return parseInt(String(raw).replace(/^0x/i, ''), 16);
  if (el.type === 'number' || el.type === 'range') return parseFloat(raw);
  return raw;
}
function fmtVal(el, v) {
  if (el.dataset.type === 'hex') return `0x${Number(v).toString(16).toUpperCase()}`;
  return v;
}

function initBindings() {
  $$('[data-cfg]').forEach((el) => {
    const path = el.dataset.cfg;
    if (el.classList.contains('seg') || el.classList.contains('fx-grid')) {
      el.addEventListener('click', (e) => {
        const b = e.target.closest('button[data-v]');
        if (!b) return;
        let v = b.dataset.v;
        if (el.dataset.type === 'int') v = parseInt(v, 10);
        setCfg(path, v);
      });
      return;
    }
    el.addEventListener('change', () => {
      if (el.type === 'checkbox') return setCfg(path, el.checked);
      const v = parseVal(el, el.value);
      if (typeof v === 'number' && Number.isNaN(v)) return toast('Enter a number', 'e');
      setCfg(path, v);
      if ('writeonly' in el.dataset) el.value = '';
    });
  });
  $('[data-cfg="led.br"]').addEventListener('input', (e) => { $('#brOut').textContent = `${Math.round(e.target.value / 2.55)}%`; });
}

function applyCfg() {
  const c = S.cfg;
  if (!c) return;
  $$('[data-cfg]').forEach((el) => {
    const v = getPath(c, el.dataset.cfg);
    if (el.classList.contains('seg') || el.classList.contains('fx-grid')) {
      $$('button', el).forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.v === String(v))));
      return;
    }
    if ('writeonly' in el.dataset || el === document.activeElement || v === undefined) return;
    if (el.type === 'checkbox') el.checked = !!v;
    else el.value = fmtVal(el, v);
  });
  $('#brandName').textContent = c.name ? c.name[0].toUpperCase() + c.name.slice(1) : 'Tink';
  $('#brOut').textContent = `${Math.round(c.led.br / 2.55)}%`;
  $('#joinHost').textContent = `${c.name}.local`;

  // ports: per-mode options and the J6 picture
  const mode = c.port.mode;
  $$('.mode-opts').forEach((d) => { d.hidden = d.dataset.show !== mode; });
  const names = { off: ['--', '--'], uart: ['TX', 'RX'], can: ['CAN TX', 'CAN RX'], i2c: ['SDA', 'SCL'] }[mode] || ['--', '--'];
  $('#j6a').textContent = names[0];
  $('#j6b').textContent = names[1];
  $('#j6c').textContent = { off: '--', in: 'IN', out: 'OUT' }[c.io35];
  $('#ioToggle').disabled = c.io35 !== 'out';
  $('#fxHint').textContent = FX_HINT[c.led.fx] || '';
  $('#eyeOpts').hidden = c.led.fx !== 'eyes';
  $('#colorField').hidden = !['solid', 'scanner', 'eyes'].includes(c.led.fx);
  $('#customLights').hidden = c.led.fx !== 'custom';

  // motor cards
  motorCards.forEach((card, i) => {
    $('[data-k=en]', card).checked = !!c.mot.en[i];
    $('[data-k=inv]', card).checked = !!c.mot.inv[i];
    const p = c.mot.pos[i];
    $$('[data-k=pos] button', card).forEach((b) => b.setAttribute('aria-pressed', String(Number(b.dataset.v) === p)));
    const twin = c.mot.pos.findIndex((q, j) => j !== i && q === p);
    const note = $('[data-k=posNote]', card);
    note.textContent = twin >= 0 ? `M${twin + 1} is also set to ${POS_NAME[p].toLowerCase()}. Give each motor its own wheel.`
      : `Drives with the ${p & 1 ? 'right' : 'left'} side.`;
    note.classList.toggle('warn', twin >= 0);
    $('.mc-name', card).textContent = `M${i + 1} · ${POS_NAME[p]}`;
    card.classList.toggle('st-off', !c.mot.en[i]);
  });
  const pos = c.mot.pos;
  const isPerm = [0, 1, 2, 3].every((w) => pos.includes(w));
  wheelMotor = isPerm ? [0, 1, 2, 3].map((w) => pos.indexOf(w)) : [0, 1, 2, 3];
  corners.forEach((el, w) => {
    const m = wheelMotor[w];
    $('.mod-name', el).innerHTML = `M${m + 1}<span class="mod-pos">${POS_SHORT[isPerm ? w : pos[m]]}</span>`;
  });

  renderSaved();
  lights.layout();
  drive.hint();
}

function applyInfo() {
  const i = S.info;
  $('#yFw').textContent = i.fw;
  $('#yBoard').textContent = i.board;
  $('#yChip').textContent = `${i.chip} rev ${i.rev}`;
  $('#yMac').textContent = i.mac;
  $('#yFlash').textContent = `${(i.flash / 1048576).toFixed(0)} MB`;
  $('#yBuilt').textContent = i.built;
}

/* ================================================================ Jetson recorder */
// The Jetson's teleop_web.py reports its camera and recording twice a second; the board passes that on in
// telemetry as `host` while it's fresh. The chip in the top bar shows it and starts / stops a recording.
let jetSeen = false;
function renderJetson(h) {
  const b = $('#jetBtn');
  if (h) jetSeen = true;
  b.hidden = !jetSeen;  // no Jetson ever: no chip
  if (!jetSeen) return;
  const mmss = (s) => `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  const CAM = { off: 'camera off', rest: 'camera resting', start: 'camera starting…', on: 'camera on', err: 'camera error' };
  let state, main, sub;
  if (!h) [state, main, sub] = ['gone', 'Jetson', 'not responding'];
  else if (h.rec) [state, main, sub] = ['rec', `REC ${mmss(h.secs || 0)}`, h.cam === 'on' ? (h.depth ? 'camera + depth' : 'camera') : CAM[h.cam] || ''];
  else if (h.pend) [state, main, sub] = ['pend', 'Starting…', 'waiting for the camera'];
  else [state, main, sub] = ['idle', 'Record', CAM[h.cam] || h.cam || ''];
  b.dataset.state = state;
  b.disabled = state === 'gone';
  $('#jetMain').textContent = main;
  $('#jetSub').textContent = sub;
  b.title = h && h.msg ? `${h.msg}${h.file ? ` · ${h.file}` : ''}` : b.title;
  renderNavChip(h);
}

// Navigation on the Jetson (nav.py): the chip turns it on and off. Goals are set on the Jetson's own page, or by a
// code block (host.send("nav", "goto", x, y)).
let navSeen = false;
function renderNavChip(h) {
  const b = $('#navBtn');
  const n = h && h.nav;
  if (n) navSeen = true;
  b.hidden = !navSeen;  // only once a Jetson that navigates has reported in
  if (b.hidden) return;
  const TEXT = { off: 'off', starting: 'starting…', mapping: 'mapping', planning: 'planning…', driving: 'driving',
    blocked: 'blocked', lost: 'lost: stopped', waiting: 'arm to go', arrived: 'arrived',
    locating: 'finding itself on the map' };
  let state, sub;
  if (!h) [state, sub] = ['gone', 'not responding'];
  else {
    const st = n.st || 'off';
    state = st === 'off' ? 'off' : st === 'driving' ? 'go' : ['blocked', 'lost', 'waiting', 'locating'].includes(st) ? 'warn' : 'map';
    sub = TEXT[st] || st;
    if (st === 'driving' && n.d != null) sub = `driving · ${n.d.toFixed(1)} m to go`;
    if (n.why && ['blocked', 'lost'].includes(st)) sub = n.why;
  }
  b.dataset.state = state;
  b.disabled = state === 'gone';
  $('#navMain').textContent = state === 'off' || state === 'gone' ? 'Navigate' : 'Nav on';
  $('#navSub').textContent = sub;
}

/* ================================================================ telemetry → screen */
let telDirty = false;
function onTelemetry() { telDirty = true; }

function renderTelemetry() {
  const t = S.tel;
  if (!t) return;
  const c = S.cfg || {};

  // header
  const armBtn = $('#armBtn');
  armBtn.classList.toggle('armed', t.arm);
  armBtn.setAttribute('aria-pressed', String(t.arm));
  $('#armLabel').textContent = t.arm ? (t.fs ? 'Armed, waiting' : 'Armed') : (t.es ? 'Hold to reset' : 'Hold to arm');
  $('#estopBanner').hidden = !t.es;
  renderJetson(t.host);
  $('#estopWhy').textContent = t.why || '';
  if (t.pw && t.pw.ok) {
    $('#battV').textContent = `${fx(t.pw.v)} V`;
    $('#battA').textContent = `${fx(t.pw.a, 1)} A`;
    const f = $('#battFill');
    f.style.width = `${t.pw.pct}%`;
    f.classList.toggle('low', t.pw.pct < 15);
    f.classList.toggle('mid', t.pw.pct >= 15 && t.pw.pct < 35);
  } else {
    $('#battV').textContent = 'no INA226';
    $('#battA').textContent = '';
  }

  const imu = t.imu || {};
  if (imu.ok) attitude.set(imu.q);
  const motorA = t.m.a.reduce((a, b) => a + b, 0);

  // status
  if (S.page === 'status') {
    corners.forEach((el, w) => renderMotor(el, wheelMotor[w], t, c, true));
    $('#ovHead').textContent = imu.ok ? `${fx(imu.e[0], 0)}°` : '--';
    $('#ovRoll').textContent = imu.ok ? `${fx(imu.e[1], 1)}°` : '--';
    $('#ovPitch').textContent = imu.ok ? `${fx(imu.e[2], 1)}°` : '--';
    $('#ovImuNote').hidden = !!imu.ok;
    const p = t.pw || {};
    $('#ovV').textContent = p.ok ? fx(p.v) : '--';
    $('#ovA').textContent = p.ok ? fx(p.a) : '--';
    $('#ovW').textContent = p.ok ? fx(p.w, 1) : '--';
    $('#ovPwrNote').textContent = p.ok ? `${p.pct}% charge, ${fx(p.wh)} Wh used since start` : 'No INA226 found on the sensor bus.';
    $('#ovState').textContent = t.es ? 'Emergency stop' : t.arm ? (t.fs ? 'Armed, no commands (failsafe)' : 'Armed') : 'Disarmed';
    $('#ovSrc').textContent = SRC_TEXT[t.src] || t.src;
    $('#ovLock').textContent = SRC_TEXT[t.lock] || t.lock;
    $('#ovMotA').textContent = `${fx(motorA)} A`;
    $('#ovNet').textContent = netSummary(t.net);
    $('#ovPort').textContent = t.port.st;
    $('#ovScr').textContent = scrSummary(t.scr);
    renderTiles(t);
    renderSensors(t);
    $('#ovRtt').textContent = S.rtt != null ? `${Math.round(S.rtt)} ms` : '--';
  }
  powerSpark.push(t.pw && t.pw.ok ? t.pw.a : motorA);

  // drive
  if (S.page === 'drive') {
    wheelMotor.forEach((m, i) => {
      const d = t.m.d[m];
      const g = $(`.tv-wheel[data-w="${i}"]`);
      const bar = $('.tv-bar', g);
      const h = Math.abs(d) * 26;
      bar.setAttribute('y', d >= 0 ? 28 - h : 28);
      bar.setAttribute('height', h);
      bar.classList.toggle('rev', d < 0);
      $(`[data-wt="${i}"]`).textContent = `${pct(d)}`;
    });
  }
  drive.hint();

  // motors
  motorCards.forEach((card, i) => {
    sparks[i].push(t.m.a[i]);
    if (S.page === 'setup') renderMotor(card, i, t, c, false);
  });

  // sensors
  if (imu.ok) {
    gyroChart.push(imu.g); accChart.push(imu.l); magChart.push(imu.m);
  }
  if (t.pw && t.pw.ok) pwrChart.push([t.pw.a, t.pw.v]);
  if (S.page === 'setup') {
    renderSensors(t);
    renderSummaries(t, c);
    $('#portState').textContent = t.port.st;
    $('#portCounts').textContent = `${t.port.rx} / ${t.port.tx} / ${t.port.err}`;
    $('#ioVal').textContent = t.io < 0 ? '-' : t.io;
    renderNet(t.net);
    $('#yUp').textContent = uptime(t.up);
    const ctl = t.sys.ctl;
    if (ctl) $('#yCtl').textContent = `${ctl.hz} Hz, step ${ctl.max} µs, worst gap ${(ctl.gap / 1000).toFixed(1)} ms`;
    $('#yHz').textContent = t.sys.gap != null ? `${t.sys.hz} Hz, worst gap ${t.sys.gap} ms` : `${t.sys.hz} Hz`;
    $('#yHeap').textContent = `${Math.round(t.sys.heap / 1024)} kB`;
    $('#yTemp').textContent = `${fx(t.sys.ct, 1)} °C`;
  }
  if (S.page === 'code') code.state();
  if (S.page === 'lights') lightsNote();
}

function scrSummary(scr) {
  if (!scr) return '--';
  const one = (s) => (!s ? 'off' : s.st === 'run' ? 'running' : s.st === 'err' ? 'error' : 'off');
  return `lights ${one(scr.l)}, sensors ${one(scr.s)}`;
}

function renderSummaries(t, c) {
  const bad = t.m.s.map((s, i) => ({ s: ST[s], i })).filter((x) => x.s === 'fault' || x.s === 'open');
  const off = t.m.s.filter((s) => ST[s] === 'off').length;
  $('#sumMotors').textContent = bad.length ? bad.map((x) => `M${x.i + 1} ${ST_TEXT[x.s]}`).join(', ')
    : `${4 - off} of 4 enabled${t.arm ? ', armed' : ''}`;
  $('#sumMotors').classList.toggle('warn', bad.length > 0);
  const imu = t.imu || {}, p = t.pw || {};
  $('#sumSensors').textContent = `IMU ${imu.ok ? 'OK' : 'not found'} · battery monitor ${p.ok ? 'OK' : 'not found'}`;
  $('#sumSensors').classList.toggle('warn', !imu.ok || !p.ok);
  $('#sumPorts').textContent = `drive from ${SRC_TEXT[c.ctrl ? c.ctrl.src : 'any']} · J6 ${t.port.st}`;
  $('#sumNet').textContent = netSummary(t.net);
  $('#sumSys').textContent = `firmware ${S.info ? S.info.fw : '--'} · up ${uptime(t.up)}`;
}

function netSummary(n) {
  if (!n) return '--';
  if (n.ip) return `${n.ssid}, ${n.ip}`;
  if (n.ap) return `hotspot "${n.ap}", ${n.apip}`;
  return n.state;
}
function uptime(ms) {
  let s = Math.floor(ms / 1000);
  const d = Math.floor(s / 86400); s %= 86400;
  const h = Math.floor(s / 3600); s %= 3600;
  const m = Math.floor(s / 60); s %= 60;
  return (d ? `${d}d ` : '') + `${h}h ${String(m).padStart(2, '0')}m ${String(s).padStart(2, '0')}s`;
}

function motorExplain(st, i, t) {
  const d = pct(t.m.d[i]);
  switch (st) {
    case 'off': return 'Disabled in settings.';
    case 'idle': return t.arm ? 'Ready.' : 'Motors are disarmed.';
    case 'run': return `Driving at ${d}%, drawing ${fx(t.m.a[i])} A.`;
    case 'open': return `Commanded ${d}% but no current flows. Check the BTS7960 cable and the motor wires.`;
    case 'fault': return `The driver reports a fault or overload (IS ${fx(t.m.v[i], 2)} V). It trips if this persists.`;
    case 'probe': return 'Probing with a short pulse...';
  }
  return '';
}

function renderMotor(el, i, t, c, compact) {
  const st = ST[t.m.s[i]] || 'idle';
  const d = t.m.d[i], target = t.m.t[i] * ((c.ctrl && c.ctrl.max) || 1);
  const pill = $('[data-k=st]', el);
  pill.textContent = ST_TEXT[st];
  pill.className = `pill ${st}`;
  $('[data-k=duty]', el).textContent = pct(d);
  if (compact) {
    el.classList.remove('st-fault', 'st-open', 'st-off');
    if (st === 'fault' || st === 'open' || st === 'off') el.classList.add(`st-${st}`);
    const f = $('.g-fill', el);
    const a = Math.abs(d) * 100;
    f.setAttribute('stroke-dasharray', `${a} 400`);
    f.setAttribute('stroke-dashoffset', d >= 0 ? -100 : -(100 - a));
    f.style.opacity = a < 0.5 ? 0 : 1;
    f.classList.toggle('rev', d < 0);
    $('.g-target', el).style.transform = `rotate(${clamp(target, -1, 1) * 90}deg)`;
    const trip = (c.mot && c.mot.trip) || 25;
    const af = $('[data-k=ampFill]', el);
    af.style.width = `${clamp(t.m.a[i] / trip, 0, 1) * 100}%`;
    af.classList.toggle('hot', t.m.a[i] > trip * 0.75);
    $('[data-k=amps]', el).textContent = `${fx(t.m.a[i])} A`;
  } else {
    $('[data-k=amps]', el).textContent = fx(t.m.a[i]);
    $('[data-k=isv]', el).textContent = fx(t.m.v[i], 3);
    $('[data-k=explain]', el).textContent = motorExplain(st, i, t);
  }
}

function renderSensors(t) {
  const imu = t.imu || {};
  $('#sHead').textContent = imu.ok ? `${fx(imu.e[0], 1)}°` : '--';
  $('#sRoll').textContent = imu.ok ? `${fx(imu.e[1], 1)}°` : '--';
  $('#sPitch').textContent = imu.ok ? `${fx(imu.e[2], 1)}°` : '--';
  (imu.cal || [0, 0, 0, 0]).forEach((v, i) => {
    const it = $(`.cal-item[data-c="${i}"]`);
    $('.cal-fg', it).style.strokeDasharray = `${(v / 3) * 88} 88`;
    it.className = `cal-item lvl-${v}`;
  });
  $('#sCalStored').textContent = imu.cs ? 'stored in flash, restored at start-up' : 'none stored';
  $('#sImuAddr').textContent = imu.ok ? `0x${imu.addr.toString(16).toUpperCase()}, ${imu.hz} Hz` : 'not found';
  $('#sImuT').textContent = imu.ok ? `${imu.tc} °C` : '--';
  if (imu.ok) {
    ['x', 'y', 'z'].forEach((a, i) => {
      $(`#g${a}`).textContent = fx(imu.g[i], 1);
      $(`#a${a}`).textContent = fx(imu.l[i], 2);
      $(`#m${a}`).textContent = fx(imu.m[i], 1);
    });
  }
  const p = t.pw || {};
  $('#pV').textContent = p.ok ? fx(p.v) : '--';
  $('#pA').textContent = p.ok ? fx(p.a) : '--';
  $('#pW').textContent = p.ok ? fx(p.w, 1) : '--';
  $('#pPct').textContent = p.ok ? `${p.pct}%` : '--';
  $('#pUsed').textContent = p.ok ? `${fx(p.wh)} Wh, ${fx(p.ah, 3)} Ah` : '--';
  $('#pAddr').textContent = p.ok ? 'answering' : 'not found';
}

/* ================================================================ charts */
class Chart {
  constructor(canvas, colors, opts = {}) {
    this.c = canvas; this.colors = colors; this.n = opts.n || 240;
    this.sym = opts.sym !== false; this.min = opts.min || 1; this.fill = !!opts.fill;
    this.data = colors.map(() => []);
    this.dirty = true;
    canvas.style.height = `${canvas.getAttribute('height')}px`;  // fixed CSS height; the bitmap follows the DPR
    charts.push(this);
  }
  push(vals) {
    if (!Array.isArray(vals)) vals = [vals];
    vals.forEach((v, i) => { const a = this.data[i]; if (!a) return; a.push(v); if (a.length > this.n) a.shift(); });
    this.dirty = true;
  }
  draw() {
    if (!this.dirty || !this.c.offsetParent) return;
    this.dirty = false;
    const c = this.c, dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    const g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const css = getComputedStyle(document.documentElement);
    const multi = this.data.length > 1 && !this.sym;  // independent scales (power chart)
    let lo = Infinity, hi = -Infinity;
    this.data.forEach((a) => a.forEach((v) => { lo = Math.min(lo, v); hi = Math.max(hi, v); }));
    if (!Number.isFinite(lo)) return;
    if (this.sym) { const m = Math.max(this.min, Math.abs(lo), Math.abs(hi)) * 1.1; lo = -m; hi = m; }
    // grid
    g.strokeStyle = 'rgba(255,255,255,.07)'; g.lineWidth = 1;
    for (let k = 1; k < 4; k++) { const y = Math.round((h * k) / 4) + 0.5; g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }
    this.data.forEach((a, si) => {
      if (!a.length) return;
      let l = lo, hh = hi;
      if (multi || !this.sym) {
        l = Math.min(...a); hh = Math.max(...a);
        const span = Math.max(hh - l, this.min); const mid = (hh + l) / 2; l = mid - span * 0.6; hh = mid + span * 0.6;
        if (this.fill && l > 0) l = 0;
      }
      const X = (i) => (i / (this.n - 1)) * w;
      const Y = (v) => h - ((v - l) / (hh - l)) * h;
      const col = this.colors[si].startsWith('--') ? css.getPropertyValue(this.colors[si]).trim() : this.colors[si];
      g.beginPath();
      const off = this.n - a.length;
      a.forEach((v, i) => (i ? g.lineTo(X(i + off), Y(v)) : g.moveTo(X(i + off), Y(v))));
      g.strokeStyle = col; g.lineWidth = 1.8; g.lineJoin = 'round'; g.stroke();
      if (this.fill && si === 0) {
        g.lineTo(X(a.length - 1 + off), h); g.lineTo(X(off), h); g.closePath();
        const grd = g.createLinearGradient(0, 0, 0, h);
        grd.addColorStop(0, col + '55'); grd.addColorStop(1, col + '00');
        g.fillStyle = grd; g.fill();
      }
      if (this.labels) {
        g.fillStyle = col; g.font = '500 13px "Barlow Condensed", sans-serif';
        g.fillText(`${fx(a[a.length - 1], this.labels[si][1])} ${this.labels[si][0]}`, 8, 16 + si * 16);
      }
    });
  }
}
const charts = [];

/* ================================================================ 3D attitude */
// Body frame: x right, y forward, z up. The quaternion from the BNO055 rotates body to world.
const V = {
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  norm: (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; },
};
function qrot(q, v) {
  const [w, x, y, z] = q;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
}
function qmul(a, b) {
  return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
}
function qslerp(a, b, t) {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  if (d < 0) { b = b.map((v) => -v); d = -d; }
  const r = d > 0.9995 ? a.map((v, i) => v + t * (b[i] - v)) : (() => {
    const th = Math.acos(d), s = Math.sin(th);
    const ka = Math.sin((1 - t) * th) / s, kb = Math.sin(t * th) / s;
    return a.map((v, i) => ka * v + kb * b[i]);
  })();
  const l = Math.hypot(...r) || 1;
  return r.map((v) => v / l);
}
const yawOf = (q) => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));

const attitude = {
  target: [1, 0, 0, 0], shown: [1, 0, 0, 0],
  set(q) { const l = Math.hypot(...q); if (l > 0.5) this.target = q.map((v) => v / l); },
  step() { this.shown = qslerp(this.shown, this.target, 0.3); },
  // the rotation actually drawn: optionally with heading zeroed
  q() {
    if (!S.tareYaw) return this.shown;
    const h = -S.tareYaw / 2;
    return qmul([Math.cos(h), 0, 0, Math.sin(h)], this.shown);
  },
};

function buildRover() {
  const faces = [];
  let layer = 0;  // 0 = chassis and wheels, 1 = parts standing on the deck
  const quad = (pts, col) => faces.push({ pts, col, layer });
  const box = (x0, x1, y0, y1, z0, z1, col, top) => {
    const p = (x, y, z) => [x, y, z];
    quad([p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1), p(x0, y1, z1)], top || col); // top
    quad([p(x0, y1, z0), p(x1, y1, z0), p(x1, y0, z0), p(x0, y0, z0)], col);       // bottom
    quad([p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1), p(x1, y1, z0)], col);       // front (+y)
    quad([p(x1, y0, z0), p(x1, y0, z1), p(x0, y0, z1), p(x0, y0, z0)], col);       // back
    quad([p(x1, y1, z0), p(x1, y1, z1), p(x1, y0, z1), p(x1, y0, z0)], col);       // right
    quad([p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1), p(x0, y1, z0)], col);       // left
  };
  const wheel = (cx, cy, cz, r, wd, col, hub) => {
    const n = 16, xo = cx - wd / 2, xi = cx + wd / 2, ring = [];
    for (let k = 0; k < n; k++) { const a = (k / n) * Math.PI * 2; ring.push([cy + Math.cos(a) * r, cz + Math.sin(a) * r]); }
    for (let k = 0; k < n; k++) {
      const [y0, z0] = ring[k], [y1, z1] = ring[(k + 1) % n];
      quad([[xo, y0, z0], [xo, y1, z1], [xi, y1, z1], [xi, y0, z0]], col);
    }
    const capL = ring.map(([y, z]) => [xo, y, z]).reverse(), capR = ring.map(([y, z]) => [xi, y, z]);
    quad(capL, cx < 0 ? hub : col);  // the outer cap shows the hub
    quad(capR, cx > 0 ? hub : col);
  };
  const alu = [208, 216, 226], deck = [150, 162, 178], tire = [62, 68, 80], hub = [170, 181, 195], hz = [245, 164, 0], cam = [44, 52, 66];
  box(-0.8, 0.8, -1.1, 1.1, 0.25, 0.62, alu, deck);
  box(-0.62, 0.62, 1.1, 1.17, 0.3, 0.5, hz);                    // front bumper
  box(-0.5, 0.5, -1.16, -1.1, 0.3, 0.46, [200, 40, 30]);          // tail light
  [[-1, 1], [1, 1], [-1, -1], [1, -1]].forEach(([sx, sy]) => wheel(sx * 1.0, sy * 0.72, 0.36, 0.36, 0.3, tire, hub));
  layer = 1;
  quad([[0, 0.55, 0.625], [-0.22, 0.12, 0.625], [0.22, 0.12, 0.625]], hz);  // forward arrow on the deck
  box(-0.3, 0.3, -0.95, -0.2, 0.62, 0.68, [92, 104, 120]);        // controller board cover
  box(-0.08, 0.08, 0.72, 0.86, 0.62, 0.92, [70, 78, 92]);         // camera mast
  box(-0.42, 0.42, 0.74, 0.92, 0.92, 1.1, cam);                  // stereo camera bar (OAK-D Lite)
  return faces;
}
const ROVER = buildRover();

class View3D {
  constructor(canvas, opts = {}) {
    this.c = canvas; this.yaw = opts.yaw ?? 0.6; this.el = opts.el ?? 0.42; this.dist = opts.dist ?? 6.2; this.ring = opts.ring !== false;
    this.home = [this.yaw, this.el];
    let drag = null;
    canvas.addEventListener('pointerdown', (e) => { drag = [e.clientX, e.clientY, this.yaw, this.el]; canvas.setPointerCapture(e.pointerId); });
    canvas.addEventListener('pointermove', (e) => {
      if (!drag) return;
      this.yaw = drag[2] - (e.clientX - drag[0]) * 0.01;
      this.el = clamp(drag[3] + (e.clientY - drag[1]) * 0.01, -0.2, 1.45);
    });
    canvas.addEventListener('pointerup', () => { drag = null; });
    canvas.addEventListener('dblclick', () => { [this.yaw, this.el] = this.home; });
    this.resize();
  }
  resize() {
    const dpr = window.devicePixelRatio || 1, w = this.c.clientWidth, h = this.c.clientHeight;
    if (!w || !h) return;
    this.c.width = Math.round(w * dpr); this.c.height = Math.round(h * dpr);
    this.w = w; this.h = h; this.dpr = dpr;
  }
  draw(q) {
    if (!this.c.offsetParent) return;
    if (this.c.clientWidth !== this.w || this.c.clientHeight !== this.h) this.resize();
    if (!this.w) return;
    const g = this.c.getContext('2d'), w = this.w, h = this.h;
    g.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    g.clearRect(0, 0, w, h);

    const cp = [this.dist * Math.cos(this.el) * Math.sin(this.yaw), -this.dist * Math.cos(this.el) * Math.cos(this.yaw), this.dist * Math.sin(this.el) + 0.4];
    const look = [0, 0, 0.45];
    const f = V.norm(V.sub(look, cp)), r = V.norm(V.cross(f, [0, 0, 1])), u = V.cross(r, f);
    const F = Math.min(w, h * 1.25) * 1.05, cx = w / 2, cy = h * 0.56;
    const proj = (p) => { const d = V.sub(p, cp); const z = V.dot(d, f); return [cx + (V.dot(d, r) * F) / z, cy - (V.dot(d, u) * F) / z, z]; };

    // ground: compass rose in the world frame
    if (this.ring) {
      g.lineWidth = 1;
      [1.2, 2.2, 3.0].forEach((rad, k) => {
        g.beginPath();
        for (let a = 0; a <= 64; a++) { const t = (a / 64) * Math.PI * 2; const p = proj([Math.cos(t) * rad, Math.sin(t) * rad, 0]); a ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]); }
        g.strokeStyle = k === 2 ? 'rgba(79,209,255,.35)' : 'rgba(255,255,255,.08)'; g.stroke();
      });
      for (let k = 0; k < 24; k++) {
        const t = (k / 24) * Math.PI * 2, inner = k % 6 === 0 ? 2.7 : 2.88;
        const a = proj([Math.cos(t) * inner, Math.sin(t) * inner, 0]), b = proj([Math.cos(t) * 3.0, Math.sin(t) * 3.0, 0]);
        g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]);
        g.strokeStyle = 'rgba(79,209,255,.45)'; g.stroke();
      }
      g.font = '700 14px "Barlow Condensed", sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
      [['N', 0, 1], ['E', 1, 0], ['S', 0, -1], ['W', -1, 0]].forEach(([l, x, y]) => {
        const p = proj([x * 3.35, y * 3.35, 0]);
        g.fillStyle = l === 'N' ? '#f5a400' : 'rgba(220,232,245,.55)'; g.fillText(l, p[0], p[1]);
      });
    }

    // shadow
    const sh = [[-0.95, -1.15], [0.95, -1.15], [0.95, 1.15], [-0.95, 1.15]].map(([x, y]) => { const p = qrot(q, [x, y, 0]); return proj([p[0], p[1], 0]); });
    g.beginPath(); sh.forEach((p, i) => (i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]))); g.closePath();
    g.fillStyle = 'rgba(0,0,0,.35)'; g.fill();

    // rover
    const L = V.norm([-0.35, -0.55, 0.85]);
    const list = [];
    for (const fc of ROVER) {
      const wp = fc.pts.map((p) => qrot(q, p));
      const n = V.norm(V.cross(V.sub(wp[1], wp[0]), V.sub(wp[2], wp[0])));
      const cen = wp.reduce((a, p) => [a[0] + p[0], a[1] + p[1], a[2] + p[2]], [0, 0, 0]).map((v) => v / wp.length);
      if (V.dot(n, V.sub(cen, cp)) >= 0) continue; // facing away
      const sp = wp.map(proj);
      const k = 0.5 + 0.55 * Math.max(0, V.dot(n, L));
      list.push({ sp, z: V.dot(V.sub(cen, cp), f), layer: fc.layer, col: fc.col.map((v) => Math.round(v * k)) });
    }
    // Painter's order: deck parts after the chassis when we look from above the deck, before it otherwise.
    const qc = [q[0], -q[1], -q[2], -q[3]];
    const above = qrot(qc, cp)[2] > 0.62;
    list.sort((a, b) => (a.layer !== b.layer ? (above ? a.layer - b.layer : b.layer - a.layer) : b.z - a.z));
    for (const p of list) {
      g.beginPath(); p.sp.forEach((s, i) => (i ? g.lineTo(s[0], s[1]) : g.moveTo(s[0], s[1]))); g.closePath();
      const c = `rgb(${p.col[0]},${p.col[1]},${p.col[2]})`;
      g.fillStyle = c; g.fill();
      g.strokeStyle = c; g.lineWidth = 0.6; g.stroke();
    }
  }
}

/* ================================================================ drive */
// A drag area. axes: 'xy' (joystick), 'y' (up/down only) or 'x' (left/right only). Springs back on release.
class Stick {
  constructor(el, onRelease) {
    this.el = el; this.knob = $('.knob', el); this.x = 0; this.y = 0; this.active = false; this.id = null;
    const setFrom = (e) => {
      const rc = el.getBoundingClientRect(), ax = el.dataset.axes;
      let x = ((e.clientX - rc.left) / rc.width) * 2 - 1, y = -(((e.clientY - rc.top) / rc.height) * 2 - 1);
      if (ax === 'y') x = 0;
      if (ax === 'x') y = 0;
      const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; }
      this.x = x; this.y = y;
      const k = ax === 'xy' ? 0.39 : 0.4;
      this.knob.style.transform = `translate(${x * rc.width * k}px, ${-y * rc.height * k}px)`;
    };
    el.addEventListener('pointerdown', (e) => {
      if (this.active) return;
      el.setPointerCapture(e.pointerId); this.id = e.pointerId; this.active = true; el.classList.add('active'); setFrom(e);
    });
    el.addEventListener('pointermove', (e) => { if (this.active && e.pointerId === this.id) setFrom(e); });
    const up = (e) => { if (e.pointerId === this.id) { this.release(); onRelease(); } };
    el.addEventListener('pointerup', up); el.addEventListener('pointercancel', up);
  }
  release() {
    if (!this.active && !this.x && !this.y) return;
    this.active = false; this.id = null; this.x = this.y = 0;
    this.el.classList.remove('active'); this.knob.style.transform = '';
  }
}

const DRIVE_MODES = {
  arrows: 'Hold the arrows: up/down on the left drives, left/right on the right turns. Keys W A S D or the arrow keys, Shift for half speed, Space stops.',
  joy: 'Drag the stick to drive. Keys W A S D or the arrow keys also work, Space stops.',
  two: 'Left stick: forward and back. Right stick: turn. Keys W A S D or the arrow keys also work, Space stops.',
  tank: 'Each stick drives one side. Keys: W/S left side, arrow up/down right side. Space stops.',
};
const KEY_ARROW = { KeyW: 'up', ArrowUp: 'up', KeyS: 'down', ArrowDown: 'down', KeyA: 'left', ArrowLeft: 'left', KeyD: 'right', ArrowRight: 'right' };

const drive = {
  mode: localStorage.getItem('tink.ctl') || 'arrows',
  keys: new Set(),
  held: new Map(),  // on-screen arrows: pointerId -> arrow
  out: { x: 0, y: 0, l: 0, r: 0 },
  source: 'none',
  releaseAt: 0,

  init() {
    const rel = () => { this.releaseAt = performance.now(); };
    this.pad = new Stick($('#pad'), rel);
    this.sl = new Stick($('#stickL'), rel);
    this.sr = new Stick($('#stickR'), rel);

    // on-screen arrows: each finger holds its own button, so up + right together works
    $$('.arw').forEach((b) => {
      b.addEventListener('pointerdown', (e) => { e.preventDefault(); b.setPointerCapture(e.pointerId); this.held.set(e.pointerId, b.dataset.a); this.paintArrows(); });
      const up = (e) => { if (this.held.delete(e.pointerId)) { rel(); this.paintArrows(); } };
      b.addEventListener('pointerup', up); b.addEventListener('pointercancel', up);
      b.addEventListener('contextmenu', (e) => e.preventDefault());
    });

    const KEYS = [...Object.keys(KEY_ARROW), 'ShiftLeft', 'ShiftRight'];
    document.addEventListener('keydown', (e) => {
      if (S.page !== 'drive' || isTyping(e.target) || !KEYS.includes(e.code)) return;
      e.preventDefault(); this.keys.add(e.code); this.paintArrows();
    });
    document.addEventListener('keyup', (e) => { if (this.keys.delete(e.code)) { rel(); this.paintArrows(); } });
    window.addEventListener('blur', () => this.release());

    $('#ctlMode').addEventListener('click', (e) => { const b = e.target.closest('button'); if (b) this.setMode(b.dataset.v); });
    this.setMode(this.mode);

    const spd = $('#spd');
    const showSpd = () => {
      $('#spdOut').textContent = `${spd.value}%`;
      $$('#spdPreset button').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.v === spd.value)));
    };
    spd.addEventListener('input', () => { localStorage.setItem('tink.spd', spd.value); showSpd(); });
    $('#spdPreset').addEventListener('click', (e) => {
      const b = e.target.closest('button'); if (!b) return;
      spd.value = b.dataset.v; localStorage.setItem('tink.spd', spd.value); showSpd();
    });
    const sv = localStorage.getItem('tink.spd'); if (sv) spd.value = sv;
    showSpd();

    window.addEventListener('gamepadconnected', (e) => { $('#dPad').textContent = e.gamepad.id.replace(/\(.*\)/, '').trim().slice(0, 32); });
    window.addEventListener('gamepaddisconnected', () => { $('#dPad').textContent = 'not connected'; });
    setInterval(() => this.tick(), 50);
  },

  setMode(m) {
    if (!DRIVE_MODES[m]) m = 'arrows';
    this.release();
    this.mode = m;
    localStorage.setItem('tink.ctl', m);
    $('#stage').dataset.mode = m;
    $('#stickR').dataset.axes = m === 'tank' ? 'y' : 'x';
    $$('#ctlMode button').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.v === m)));
    $('#dThrL').textContent = m === 'tank' ? 'Left' : 'Throttle';
    $('#dTurnL').textContent = m === 'tank' ? 'Right' : 'Turn';
    this.hint();
  },

  pressed() {  // arrows held on screen or on the keyboard
    const p = new Set(this.held.values());
    this.keys.forEach((k) => { if (KEY_ARROW[k]) p.add(KEY_ARROW[k]); });
    return p;
  },
  paintArrows() {
    const p = this.pressed();
    $$('.arw').forEach((b) => b.classList.toggle('on', p.has(b.dataset.a)));
  },

  release() {
    this.keys.clear(); this.held.clear();
    [this.pad, this.sl, this.sr].forEach((s) => s && s.release());
    if (this.pad) this.paintArrows();
  },

  readGamepad() {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    const gp = [...pads].find((p) => p && p.connected);
    if (!gp) return null;
    const dz = (v) => (Math.abs(v) < 0.12 ? 0 : (v - Math.sign(v) * 0.12) / 0.88);
    const lx = dz(gp.axes[0] || 0), ly = -dz(gp.axes[1] || 0), rx = dz(gp.axes[2] || 0), ry = -dz(gp.axes[3] || 0);
    if (gp.buttons[1] && gp.buttons[1].pressed && !this.gpB) estop();  // B / circle
    this.gpB = gp.buttons[1] && gp.buttons[1].pressed;
    return { lx, ly, rx, ry };
  },

  tick() {
    let x = 0, y = 0, l = null, r = null, src = 'none';
    const m = this.mode;
    const gp = this.readGamepad();
    const touch = this.held.size || this.pad.active || this.sl.active || this.sr.active;
    const keyArrows = [...this.keys].some((k) => KEY_ARROW[k]);
    if (touch) {
      if (m === 'arrows') {
        const p = new Set(this.held.values());
        y = (p.has('up') ? 1 : 0) - (p.has('down') ? 1 : 0);
        x = (p.has('right') ? 1 : 0) - (p.has('left') ? 1 : 0);
        src = 'arrows';
      } else if (m === 'joy') { x = this.pad.x; y = this.pad.y; src = 'joystick'; }
      else if (m === 'two') { y = this.sl.y; x = this.sr.x; src = 'two sticks'; }
      else { l = this.sl.y; r = this.sr.y; src = 'tank sticks'; }
    } else if (keyArrows) {
      const half = this.keys.has('ShiftLeft') || this.keys.has('ShiftRight') ? 0.5 : 1;
      const k = (c) => (this.keys.has(c) ? 1 : 0);
      if (m === 'tank') { l = (k('KeyW') - k('KeyS')) * half; r = (k('ArrowUp') - k('ArrowDown')) * half; }
      else {
        y = clamp(k('KeyW') + k('ArrowUp') - k('KeyS') - k('ArrowDown'), -1, 1) * half;
        x = clamp(k('KeyD') + k('ArrowRight') - k('KeyA') - k('ArrowLeft'), -1, 1) * half;
      }
      src = 'keyboard';
    } else if (gp && (gp.lx || gp.ly || gp.rx || gp.ry)) {
      if (m === 'tank') { l = gp.ly; r = gp.ry; } else { y = gp.ly; x = gp.rx || gp.lx; }
      src = 'gamepad';
    }
    const active = src !== 'none';
    if (active) this.releaseAt = performance.now();
    this.source = src;
    const k = Number($('#spd').value) / 100;
    if (m === 'tank' && l == null) { l = clamp(y + x, -1, 1); r = clamp(y - x, -1, 1); }
    this.out = { x: x * k, y: y * k, l: (l || 0) * k, r: (r || 0) * k };
    if (S.page === 'drive') {
      $('#dThr').textContent = pct(m === 'tank' ? this.out.l : this.out.y);
      $('#dTurn').textContent = pct(m === 'tank' ? this.out.r : this.out.x);
      $('#dInput').textContent = src;
    }
    // keep sending while active, and for 300 ms after release so the rover sees the zero
    if (!S.connected || !(active || performance.now() - this.releaseAt < 300)) return;
    if (!S.tel || !S.tel.arm) return;
    if (m === 'tank') send({ t: 'tank', l: +this.out.l.toFixed(3), r: +this.out.r.toFixed(3) });
    else send({ t: 'drive', x: +this.out.x.toFixed(3), y: +this.out.y.toFixed(3) });
  },

  hint() {
    const t = S.tel, c = S.cfg;
    const mine = S.kind === 'ws' ? 'web' : 'usb';
    const locked = c && c.ctrl.src !== 'any' && c.ctrl.src !== mine;
    let note = '';
    if (!S.connected) note = 'Not connected to the rover.';
    else if (locked) note = `Driving is locked to ${SRC_TEXT[c.ctrl.src]}. Change it in Setup › Ports and control.`;
    else if (t && t.es) note = `Emergency stop${t.why ? `: ${t.why}` : ''}. Hold the arm button to clear it.`;
    else if (t && !t.arm) note = 'The motors are off. Hold the arm button to drive.';
    $('#driveNote').hidden = !note;
    $('#driveNoteText').textContent = note;
    $('#armInline').hidden = !S.connected || !t || t.arm || locked;
    $('#armInline').textContent = t && t.es ? 'Hold to reset' : 'Hold to arm';
    $('#stage').classList.toggle('locked', !!note);
    $('#padHint').textContent = DRIVE_MODES[this.mode];
  },
};

/* ================================================================ motors page */
const motorCards = [];
const corners = [];
const sparks = [];
let testTimer = null;

function initMotors() {
  const tplC = $('#tplCorner'), tplM = $('#tplMotorCard');
  $$('.corner').forEach((slot, i) => {
    const el = tplC.content.firstElementChild.cloneNode(true);
    $('.mod-name', el).textContent = `M${i + 1}`;
    slot.appendChild(el);
    corners.push(el);
  });
  const wrap = $('#motorCards');
  for (let i = 0; i < 4; i++) {
    const card = tplM.content.firstElementChild.cloneNode(true);
    $('.mc-name', card).textContent = `M${i + 1}`;
    $('.mc-where', card).textContent = MOTOR_WHERE[i];
    wrap.appendChild(card);
    motorCards.push(card);
    sparks.push(new Chart($('[data-k=spark]', card), ['--trace'], { n: 300, sym: false, min: 0.5, fill: true }));

    $('[data-k=en]', card).addEventListener('change', (e) => setCfg(`mot.en.${i}`, e.target.checked));
    $('[data-k=inv]', card).addEventListener('change', (e) => setCfg(`mot.inv.${i}`, e.target.checked));
    $('[data-k=pos]', card).addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (!b) return;
      // Picking a wheel another motor already has swaps the two, so every wheel keeps exactly one motor.
      const want = Number(b.dataset.v), pos = [...motorPositions()];
      const other = pos.findIndex((q, j) => j !== i && q === want);
      if (other >= 0) pos[other] = pos[i];
      pos[i] = want;
      setCfg('mot.pos', pos);
    });
    $('[data-k=probe]', card).addEventListener('click', () => send({ t: 'probe', m: i }));

    const sl = $('[data-k=test]', card), out = $('[data-k=testOut]', card);
    const sendTest = () => {
      const d = [0, 0, 0, 0]; d[i] = Number(sl.value) / 100;
      send({ t: 'motors', d });
    };
    sl.addEventListener('input', () => {
      out.textContent = `${sl.value}%`;
      if (!S.tel || !S.tel.arm) { if (Number(sl.value) !== 0) toast('Hold the arm button first', 'w'); sl.value = 0; out.textContent = '0%'; return; }
      sendTest();
      clearInterval(testTimer);
      testTimer = setInterval(sendTest, 100);
    });
    const springBack = () => { clearInterval(testTimer); sl.value = 0; out.textContent = '0%'; send({ t: 'motors', d: [0, 0, 0, 0] }); };
    sl.addEventListener('pointerup', springBack);
    sl.addEventListener('pointercancel', springBack);
    sl.addEventListener('keyup', springBack);
  }
}

/* ================================================================ sensors page */
function initSensors() {
  $('#calSave').addEventListener('click', () => send({ t: 'imu', op: 'save' }));
  $('#calClear').addEventListener('click', () => send({ t: 'imu', op: 'clear' }));
  $('#imuReset').addEventListener('click', () => send({ t: 'imu', op: 'reset' }));
  $('#tareBtn').addEventListener('click', () => { S.tareYaw = yawOf(attitude.shown); localStorage.setItem('tink.tare', S.tareYaw); });
  $('#untareBtn').addEventListener('click', () => { S.tareYaw = 0; localStorage.removeItem('tink.tare'); });
}

/* ================================================================ ports page */
function initPorts() {
  $('#ioToggle').addEventListener('click', () => send({ t: 'io', v: S.tel && S.tel.io === 1 ? 0 : 1 }));
  $('#i2cScan').addEventListener('click', () => { $('#i2cResult').textContent = 'Scanning...'; send({ t: 'i2c_scan' }); });
  $('#canForm').addEventListener('submit', (e) => {
    e.preventDefault();
    const id = parseInt($('#canId').value.replace(/^0x/i, ''), 16);
    const bytes = ($('#canData').value.match(/[0-9a-f]{2}/gi) || []).slice(0, 8).map((h) => parseInt(h, 16));
    if (Number.isNaN(id)) return toast('The CAN ID must be hex, e.g. 123', 'e');
    send({ t: 'can_send', id, ext: id > 0x7ff, data: bytes });
  });
}

function renderI2c(found) {
  $('#i2cResult').textContent = found.length ? `${found.length} device${found.length > 1 ? 's' : ''} answered` : 'Nothing answered. Check the wiring and pull-ups.';
  $('#i2cList').innerHTML = '';
  found.forEach((a) => {
    const li = document.createElement('li');
    li.innerHTML = `<b>0x${a.toString(16).toUpperCase().padStart(2, '0')}</b>`;
    li.append(I2C_NAMES[a] || 'unknown device');
    $('#i2cList').appendChild(li);
  });
}

function canFrame(f) {
  const log = $('#canLog');
  const empty = $('.empty', log); if (empty) empty.remove();
  const row = document.createElement('div');
  row.className = `row-f${f.tx ? ' tx' : ''}`;
  row.innerHTML = '<span></span><span></span><span></span>';
  row.children[0].textContent = f.tx ? 'TX' : 'RX';
  row.children[1].textContent = `0x${f.id.toString(16).toUpperCase().padStart(f.x ? 8 : 3, '0')}`;
  row.children[2].textContent = f.d;
  const atBottom = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
  log.appendChild(row);
  while (log.children.length > 200) log.firstChild.remove();
  if (atBottom) log.scrollTop = log.scrollHeight;
}

/* ================================================================ lights page */
const FX_HINT = {
  status: 'Shows what the rover is doing: green when armed, blue when online, violet when hosting its own network, flashing red on an emergency stop.',
  eyes: 'The headlights become two eyes that blink, glance around, look into turns, squint when braking, doze off when left alone and wake up when you drive. 4 + 4 pixels: put them on one strip (8) or one eye per strip (4 and 4).',
  drive: 'Strip 1 works as headlights. Strip 2 is tail lights with brake, reverse and turn indicators.',
  solid: 'Both strips in one colour.',
  rainbow: 'A slow rainbow along both strips.',
  scanner: 'A light sweeping back and forth in the chosen colour.',
  custom: 'Drawn by your lights script (Code page). Its controls appear below.',
  off: 'Both strips dark.',
};
const lights = {
  rows: [],
  layout() {
    const c = S.cfg; if (!c) return;
    this.rows = [0, 1].map((s) => {
      const row = $(`#ledRow${s}`);
      const n = Math.min(c.led.n[s], 48);
      if (row.children.length !== n) { row.innerHTML = ''; for (let i = 0; i < n; i++) { const d = document.createElement('span'); d.className = 'led'; row.appendChild(d); } }
      return [...row.children];
    });
  },
  draw(t) {
    const c = S.cfg; if (!c || S.page !== 'lights') return;
    const col = c.led.color, br = c.led.br / 255, tel = S.tel || {};
    const hex = (h) => [parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16)];
    const base = hex(col);
    const eyePx = c.led.fx === 'eyes' ? eyeSim.frame(t, c, tel, base, this.rows.map((r) => r.length)) : null;
    this.rows.forEach((row, s) => {
      const n = row.length;
      row.forEach((d, i) => {
        let rgb = [0, 0, 0];
        switch (c.led.fx) {
          case 'solid': rgb = base; break;
          case 'rainbow': { const h = (t * 0.2 + i / n) % 1; rgb = hsl(h); break; }
          case 'scanner': { const pos = (0.5 - 0.5 * Math.cos(t * 2.5)) * (n - 1); const k = Math.max(0, 1 - Math.abs(i - pos) / 3); rgb = base.map((v) => v * k); break; }
          case 'eyes': rgb = eyePx[s][i] || [0, 0, 0]; break;
          case 'custom': rgb = [46, 52, 64]; break;  // drawn by the script on the rover; no preview here
          case 'drive': rgb = s === 0 ? [255, 242, 217] : [255, 0, 0].map((v) => v * (tel.arm ? 1 : 0.35)); break;
          case 'status': {
            const breathe = 0.25 + 0.75 * (0.5 - 0.5 * Math.cos((t * 6.2832) / 3));
            if (tel.es) rgb = (t % 0.5 < 0.25) ? [255, 5, 5] : [40, 0, 0];
            else if (tel.arm) rgb = [26, 255, 115];
            else if (tel.net && tel.net.ap && !tel.net.ip) rgb = [153, 51, 255].map((v) => v * breathe);
            else rgb = [26, 115, 255].map((v) => v * breathe);
            break;
          }
        }
        const k = 0.35 + 0.65 * br;
        d.style.background = c.led.fx === 'off' ? '#111' : `rgb(${rgb.map((v) => Math.round(v * k)).join(',')})`;
        d.style.boxShadow = c.led.fx === 'off' ? '' : `0 0 10px rgba(${rgb.map((v) => Math.round(v * k)).join(',')},.6)`;
      });
    });
  },
};
/* Same eye animation as src/leds.cpp (eyes::frame), so the preview behaves like the rover. */
const eyeSim = {
  gaze: 0, gazeVel: 0, gazeTarget: 0, lid: [0, 0], width: 0.6, level: 0, col: [0, 0, 0],
  blinkT: -1, blinkLen: 0.16, queued: 0, nextBlink: 0, nextLook: 0, surprise: 0, brace: 0,
  quietSince: 0, lastFwd: 0, fwdRate: 0, lastT: -1, lastMood: 'wake', wakeAt: -1, lastArm: false,
  blink(n = 1, len = 0.16) { if (this.blinkT < 0) this.blinkT = 0; this.blinkLen = len; this.queued = Math.max(this.queued, n - 1); },
  frame(t, c, tel, base, n) {
    const clamp = (v, a, b) => Math.min(b, Math.max(a, v)), rnd = (a, b) => a + (b - a) * Math.random();
    const appr = (v, g, r, dt) => v + (g - v) * (1 - Math.exp(-r * dt));
    const dt = this.lastT < 0 || t - this.lastT > 0.5 ? 0.016 : clamp(t - this.lastT, 0.001, 0.1);
    if (this.lastT < 0) { this.nextBlink = t + 2; this.nextLook = t + 1; this.quietSince = t; }
    this.lastT = t;
    let l = 0, r = 0, nl = 0, nr = 0;
    const d = (tel.m && tel.m.d) || [0, 0, 0, 0];
    c.mot.pos.forEach((p, i) => { if (p & 1) { r += d[i]; nr++; } else { l += d[i]; nl++; } });
    l = nl ? l / nl : 0; r = nr ? r / nr : 0;
    const fwd = (l + r) / 2, turn = (l - r) / 2, moving = Math.abs(fwd) > 0.04 || Math.abs(turn) > 0.06;
    this.fwdRate = appr(this.fwdRate, (Math.abs(fwd) - Math.abs(this.lastFwd)) / dt, 20, dt); this.lastFwd = fwd;
    const arm = !!tel.arm, es = !!tel.es, net = tel.net || {}, online = !!net.ip, ap = !!net.ap && !online;
    if (moving || arm !== this.lastArm || es) {
      if (this.lastMood === 'sleep' || this.lastMood === 'drowsy') { this.surprise = 1; this.blink(2, 0.12); }
      this.quietSince = t;
    }
    this.lastArm = arm;
    const quiet = t - this.quietSince;
    const mood = es ? 'alarm' : arm && tel.fs ? 'lost' : this.wakeAt < 0 || t - this.wakeAt < 2 ? 'wake' : moving ? 'drive'
      : arm ? 'alert' : quiet > 120 ? 'sleep' : quiet > 45 ? 'drowsy' : 'idle';
    if (mood !== this.lastMood && (mood === 'alert' || mood === 'alarm')) this.blink(1, 0.12);
    this.lastMood = mood;

    let tcol = base.map((v) => v / 255), tOpen = 1, tWidth = 0.6, tLevel = 0.7, sqL = 0, sqR = 0, gazeK = 260, wander = true;
    let lookEvery = [1.5, 4], lookRange = 0.7, blinkEvery = [2.5, 6];
    switch (mood) {
      case 'wake': {
        if (this.wakeAt < 0) this.wakeAt = t;
        const a = t - this.wakeAt;
        tOpen = a < 0.35 ? 0 : a < 0.6 ? 0.45 : a < 0.75 ? 0.1 : 1;
        this.gazeTarget = a < 1 ? 0 : a < 1.35 ? -0.8 : a < 1.7 ? 0.8 : 0;
        tLevel = 0.75; wander = false; this.blinkT = -1; this.nextBlink = t + 2; break;
      }
      case 'idle':
        tLevel = 0.55 * (0.88 + 0.12 * Math.sin(t * 1.6));
        if (!online && !ap) { lookEvery = [0.6, 1.6]; lookRange = 0.95; }
        break;
      case 'drowsy':
        tOpen = (t % 11) > 9.6 ? 0.12 : 0.45 + 0.1 * Math.sin(t * 0.7); tLevel = 0.35;
        lookEvery = [5, 10]; lookRange = 0.35; blinkEvery = [3, 7]; gazeK = 40; break;
      case 'sleep':
        tOpen = 0.25 + 0.15 * (0.5 - 0.5 * Math.cos((t * 6.2832) / 5)); tLevel = 0.45;
        this.gazeTarget = 0; wander = false; this.blinkT = -1; this.nextBlink = t + 1; break;
      case 'alert': tLevel = 0.85; tWidth = 0.5; lookEvery = [0.8, 2.5]; lookRange = 0.55; break;
      case 'drive': {
        const sp = Math.abs(fwd);
        wander = false; gazeK = 120; tLevel = 0.75 + 0.25 * sp; tWidth = 0.65 - 0.25 * sp;
        this.gazeTarget = clamp(turn * 2.2, -1, 1);
        if (turn > 0.08) sqR = 0.3 * clamp(turn * 3, 0, 1);
        if (turn < -0.08) sqL = 0.3 * clamp(-turn * 3, 0, 1);
        if (fwd < -0.04) { this.gazeTarget = clamp(this.gazeTarget + 0.75 * Math.sin(t * 2.4), -1, 1); tWidth = 0.75; tOpen = 0.85; tLevel = 0.6; }
        blinkEvery = [4, 9]; break;
      }
      case 'lost': tcol = [1, 0.5, 0]; tLevel = 0.8; sqL = 0.35; lookEvery = [0.25, 0.6]; lookRange = 0.95; break;
      case 'alarm':
        tcol = [1, 0.02, 0.02]; tOpen = 0.7; tWidth = 0.9; tLevel = 0.45 + 0.55 * (0.5 + 0.5 * Math.sin(t * 7.5));
        this.gazeTarget = 0; wander = false; break;
    }
    if (mood === 'drive') {
      if (this.fwdRate > 1.2) this.surprise = Math.max(this.surprise, clamp(this.fwdRate / 3, 0, 1));
      if (this.fwdRate < -1.2) this.brace = Math.max(this.brace, clamp(-this.fwdRate / 3, 0, 1));
    }
    this.surprise = Math.max(0, this.surprise - dt * 2.5); this.brace = Math.max(0, this.brace - dt * 2);
    tOpen = clamp(tOpen + 0.3 * this.surprise - 0.35 * this.brace, 0, 1);
    tWidth += 0.35 * this.surprise - 0.15 * this.brace;
    tLevel = clamp(tLevel + 0.3 * this.surprise + 0.2 * this.brace, 0, 1);
    if (wander && t >= this.nextLook) {
      const q = rnd(-1, 1);
      this.gazeTarget = Math.random() < 0.3 ? 0 : clamp(lookRange * q * Math.abs(q) * 1.3, -lookRange, lookRange);
      this.nextLook = t + rnd(...lookEvery);
    }
    if (mood !== 'wake' && mood !== 'sleep' && t >= this.nextBlink) {
      this.blink(Math.random() < 0.2 ? 2 : 1, mood === 'drowsy' ? 0.45 : 0.16);
      this.nextBlink = t + rnd(...blinkEvery);
    }
    const cK = 2 * Math.sqrt(gazeK);
    this.gazeVel += (gazeK * (this.gazeTarget - this.gaze) - cK * this.gazeVel) * dt;
    this.gaze = clamp(this.gaze + this.gazeVel * dt, -1.2, 1.2);
    let shut = 0;
    if (this.blinkT >= 0) {
      this.blinkT += dt;
      const b = this.blinkT / this.blinkLen;
      if (b >= 1) { this.blinkT = this.queued > 0 ? 0 : -1; this.queued = Math.max(0, this.queued - 1); }
      else shut = b < 0.4 ? b / 0.4 : 1 - (b - 0.4) / 0.6;
    }
    const lr = mood === 'sleep' || mood === 'drowsy' ? 3 : 14;
    this.lid[0] = appr(this.lid[0], tOpen * (1 - sqL), lr, dt);
    this.lid[1] = appr(this.lid[1], tOpen * (1 - sqR), lr, dt);
    this.width = appr(this.width, tWidth, 6, dt);
    this.level = appr(this.level, tLevel, 8, dt);
    this.col = this.col.map((v, i) => v + (tcol[i] - v) * (1 - Math.exp(-5 * dt)));

    const out = [new Array(n[0]).fill(null), new Array(n[1]).fill(null)];
    const both = n[0] && n[1], m = both ? Math.min(n[0], n[1]) : Math.floor((n[0] || n[1]) / 2);
    if (m < 1) return out;
    const mid = (m - 1) / 2, sig = Math.max(0.25, this.width * (m / 4));
    for (let e = 0; e < 2; e++) {
      const open = this.lid[e] * (1 - shut), half = open * (mid + 0.8), centre = mid + clamp(this.gaze, -1, 1) * mid * 0.9;
      const lidK = clamp(open * 3, 0, 1);
      for (let j = 0; j < m; j++) {
        let v = 0.18 + 0.82 * Math.exp(-((j - centre) ** 2) / (2 * sig * sig));
        if (mood === 'alarm') { const nose = e === 0 ? j / Math.max(1, m - 1) : 1 - j / Math.max(1, m - 1); v *= 0.55 + 0.7 * nose; }
        const k = v * clamp((half - Math.abs(j - mid)) / 0.8 + 0.5, 0, 1) * lidK * this.level;
        const pe = c.led.eyeRev ? 1 - e : e;
        let pj = c.led.eyeRev ? m - 1 - j : j;
        if (c.led.eyeMirror && pe === 1) pj = m - 1 - pj;
        const s = both ? pe : n[0] ? 0 : 1, i = both ? pj : pe * m + pj;
        if (i < n[s]) out[s][i] = this.col.map((x) => 255 * clamp(x * k, 0, 1));
      }
    }
    return out;
  },
};
function hsl(h) {
  const f = (n) => { const k = (n + h * 12) % 12; return 255 * (0.5 - 0.5 * Math.max(-1, Math.min(k - 3, 9 - k, 1))); };
  return [f(0), f(8), f(4)];
}

/* ================================================================ code blocks (Lua scripts) */
const STARTER = {
  lights: `-- Lights script. Pick the "Custom" effect on the Lights page to see it.
-- Each frame starts dark: set the pixels you want lit.
ui.color("col", "Colour", "#00a0ff")
ui.slider("speed", "Wave speed", 0, 10, 3)

function frame(t, rover)
  local r, g, b = ui.get("col")
  for s = 1, 2 do
    for i = 1, led.count(s) do
      local k = 0.5 + 0.5 * math.sin(t * ui.get("speed") + i * 0.6)   -- a gentle wave
      led.set(s, i, r * k, g * k, b * k)
    end
  end
end
`,
  sensors: `-- Sensors script. Declare values with sensor.add, then publish them in read().
interval = 1000   -- ms between read() calls
sensor.add("uptime", "Uptime", "s", {decimals = 0})

function setup()
  -- wake up your sensor here
end

function read()
  sensor.set("uptime", millis() / 1000)
end
`,
};

const EXAMPLES = {
  lights: {
    'Scanner with controls': `-- A light sweeping back and forth. Speed, colour and tail are set on the Lights page.
ui.slider("speed", "Speed", 0.2, 5, 1.5, 0.1)
ui.color("col", "Colour", "#ff1a00")
ui.slider("tail", "Tail length", 1, 8, 3, 1)

function frame(t, rover)
  local r, g, b = ui.get("col")
  local tail = ui.get("tail")
  for s = 1, 2 do
    local n = led.count(s)
    local pos = (0.5 - 0.5 * math.cos(t * ui.get("speed") * math.pi)) * (n - 1) + 1
    for i = 1, n do
      local k = math.max(0, 1 - math.abs(i - pos) / tail)
      led.set(s, i, r * k, g * k, b * k)
    end
  end
end
`,
    'Battery gauge': `-- Strip 1 is a battery gauge: green when full, red when empty. Strip 2 shows the state.
function frame(t, rover)
  local n = led.count(1)
  local pct = rover.battery or 0
  local lit = math.floor(pct / 100 * n + 0.5)
  for i = 1, lit do
    led.set(1, i, led.hsv(pct / 300, 1, 1))   -- hue 0 = red, 1/3 = green
  end
  if rover.estop then
    if t % 0.5 < 0.25 then led.fill(2, 255, 0, 0) end
  elseif rover.armed then
    led.fill(2, 0, 255, 80)
  else
    led.fill(2, 0, 60, 255)
  end
end
`,
    'Jetson navigation buttons': `-- Buttons on the Lights page for the Jetson's navigation (teleop_web.py + nav.py),
-- and the front strip showing what it's doing: blue while mapping, green while driving, amber when stuck.
ui.button("nav", "Navigation on / off")
ui.button("home", "Drive back to the start")
ui.button("fwd", "Go 2 m ahead")
ui.button("cancel", "Cancel the goal")

function frame(t, rover)
  if ui.pressed("nav") then host.send("nav", "toggle") end
  if ui.pressed("home") then host.send("nav", "home") end
  if ui.pressed("fwd") then host.send("nav", "goto", 2, 0) end
  if ui.pressed("cancel") then host.send("nav", "clear") end

  local st = host.nav()           -- nil: no Jetson
  local r, g, b = 0, 0, 0
  if st == "mapping" or st == "planning" or st == "arrived" then r, g, b = 0, 60, 255
  elseif st == "driving" then r, g, b = 0, 255, 80
  elseif st == "blocked" or st == "lost" or st == "waiting" then
    if t % 0.6 < 0.3 then r, g, b = 255, 140, 0 end
  end
  local n = led.count(1)
  for i = 1, n do
    local k = st == "driving" and (0.35 + 0.65 * ((i / n + t) % 1)) or 1
    led.set(1, i, r * k, g * k, b * k)
  end
end
`,
    'Police lights': `-- Red and blue flashes, switched on the Lights page. "White flash" gives a short burst.
ui.toggle("on", "Police lights", true)
ui.button("flash", "White flash")
local flashUntil = 0

function frame(t, rover)
  if ui.pressed("flash") then flashUntil = t + 0.4 end
  if t < flashUntil then
    led.fill(1, 255, 255, 255)
    led.fill(2, 255, 255, 255)
    return
  end
  if not ui.get("on") then return end
  local phase = math.floor(t * 8) % 4       -- left half, pause, right half, pause
  for s = 1, 2 do
    local n = led.count(s)
    for i = 1, n do
      local left = i <= n / 2
      if left and phase == 0 then led.set(s, i, 255, 0, 0) end
      if not left and phase == 2 then led.set(s, i, 0, 0, 255) end
    end
  end
end
`,
    'Speed bar and indicators': `-- Front strip: a bar that grows with speed (blue forward, violet reverse).
-- Rear strip: tail light, with orange indicators when turning.
function frame(t, rover)
  local n = led.count(1)
  local lit = math.floor(math.abs(rover.throttle) * n + 0.5)
  for i = 1, lit do
    if rover.throttle >= 0 then led.set(1, i, 0, 120, 255) else led.set(1, i, 160, 0, 255) end
  end
  local m = led.count(2)
  led.fill(2, 60, 0, 0)
  local blink = t % 0.7 < 0.35
  if blink and rover.turn > 0.15 then
    for i = m - m // 4 + 1, m do led.set(2, i, 255, 120, 0) end
  end
  if blink and rover.turn < -0.15 then
    for i = 1, m // 4 do led.set(2, i, 255, 120, 0) end
  end
end
`,
    'Obstacle warning': `-- Uses rover.s.dist from the "Distance (VL53L0X)" sensors example:
-- the closer an obstacle, the redder the lights and the faster they flash.
function frame(t, rover)
  local d = rover.s.dist
  for s = 1, 2 do
    if not d then
      led.fill(s, 0, 0, 40)
    else
      local k = math.max(0, math.min(1, 1 - d / 100))   -- 100 cm or more = calm green
      if k < 0.1 or (t * (1 + 8 * k)) % 1 < 0.5 then led.fill(s, led.hsv(0.33 * (1 - k), 1, 1)) end
    end
  end
end
`,
  },
  sensors: {
    'Temperature and humidity (SHT3x)': `-- Temperature and humidity from an SHT30/SHT31/SHT35 on the sensor bus
-- (address 0x44, or 0x45 when its ADDR pin is high).
local ADDR = 0x44
interval = 500
sensor.add("temp", "Temperature", "°C", {decimals = 1, warn_above = 45})
sensor.add("hum", "Humidity", "%", {decimals = 0, min = 0, max = 100})

function setup()
  if not i2c.probe(ADDR) then print("No SHT3x at 0x44. Check the wiring, or try 0x45.") end
  i2c.write(ADDR, 0x24, 0x00)          -- start the first measurement
end

function read()
  local d = {i2c.read(ADDR, nil, 6)}   -- the result of the measurement started last time
  if #d == 6 then
    local t = (d[1] << 8) | d[2]
    local h = (d[4] << 8) | d[5]
    sensor.set("temp", -45 + 175 * t / 65535)
    sensor.set("hum", 100 * h / 65535)
  else
    sensor.set("temp", nil)
    sensor.set("hum", nil)
  end
  i2c.write(ADDR, 0x24, 0x00)          -- start the next one (ready after 15 ms)
end
`,
    'Distance (VL53L0X)': `-- Distance from a VL53L0X time-of-flight sensor (address 0x29) in its simple single-shot mode.
-- Emergency-stops the rover when something is closer than STOP_CM while it drives forward.
local ADDR = 0x29
local STOP_CM = 12
interval = 60
sensor.add("dist", "Distance", "cm", {min = 0, max = 200, warn_below = 25, decimals = 0})

function setup()
  local id = i2c.read(ADDR, 0xC0, 1)
  if id ~= 0xEE then print("No VL53L0X found (model id " .. tostring(id) .. ")") end
  i2c.write(ADDR, 0x00, 0x01)          -- start a measurement
end

function read()
  local status = i2c.read(ADDR, 0x13, 1)
  if not status or status & 0x07 == 0 then return end   -- not ready yet
  local hi, lo = i2c.read(ADDR, 0x1E, 2)
  i2c.write(ADDR, 0x0B, 0x01)          -- clear the ready flag
  i2c.write(ADDR, 0x00, 0x01)          -- start the next measurement
  if not hi then return end
  local mm = (hi << 8) | lo
  if mm > 20 and mm < 2000 then sensor.set("dist", mm / 10) else sensor.set("dist", nil) end
  local cm = sensor.get("dist")
  if cm and cm < STOP_CM and rover.armed and rover.throttle > 0.05 then
    rover.estop("obstacle at " .. math.floor(cm) .. " cm")
  end
end
`,
    'Bumper switch (GPIO35)': `-- A bumper switch between GPIO35 (J6 pin 8) and GND: pressing it stops the rover.
-- Set Setup > Ports > Spare pin GPIO35 to Off first, so the script may use the pin.
interval = 20
sensor.add("bump", "Bumper", "", {decimals = 0, warn_above = 0.5})
local was = 0

function setup()
  gpio.mode(35, "in_pullup")
end

function read()
  local pressed = gpio.read(35) == 0 and 1 or 0
  sensor.set("bump", pressed)
  if pressed == 1 and was == 0 then
    print("bumper hit")
    if rover.armed then rover.estop("bumper") end
  end
  was = pressed
end
`,
    'I2C scan': `-- Lists everything on the sensor bus in the console (Setup > System) every 5 s,
-- and shows how many devices answered on the Status page.
interval = 5000
sensor.add("found", "I2C devices", "", {decimals = 0})

function read()
  local list = {}
  for a = 0x08, 0x77 do
    if i2c.probe(a) then list[#list + 1] = string.format("0x%02X", a) end
  end
  sensor.set("found", #list)
  print("I2C: " .. (#list > 0 and table.concat(list, " ") or "nothing answered"))
end
`,
  },
};

const code = {
  tab: localStorage.getItem('tink.codeTab') || 'lights',
  buf: { lights: { text: null, saved: null }, sensors: { text: null, saved: null } },
  incoming: { lights: '', sensors: '' },
  decl: { ver: -1, ui: [], sensors: [] },
  saving: null,
  saveErr: { lights: '', sensors: '' },

  init() {
    const ta = $('#codeText');
    $('#codeTab').addEventListener('click', (e) => { const b = e.target.closest('button'); if (b) this.show(b.dataset.v); });
    ta.addEventListener('input', () => { this.cur().text = ta.value; this.draft(); this.gutter(); this.dirty(); });
    ta.addEventListener('scroll', () => { $('#codeGutter').scrollTop = ta.scrollTop; });
    ta.addEventListener('keydown', (e) => this.key(e));
    $('#codeSave').addEventListener('click', () => this.save());
    $('#codeRun').addEventListener('click', () => send({ t: 'script', w: this.tab, op: 'run' }));
    $('#codeStop').addEventListener('click', () => send({ t: 'script', w: this.tab, op: 'stop' }));
    $('#codeRevert').addEventListener('click', () => {
      const b = this.cur();
      if (b.saved == null) return;
      b.text = b.saved; localStorage.removeItem(`tink.code.${this.tab}`); this.fill();
    });
    $('#codeExample').addEventListener('change', (e) => {
      const name = e.target.value; e.target.value = '';
      if (!name) return;
      const b = this.cur();
      if (this.isDirty() && !confirm('Replace your unsaved changes with the example?')) return;
      b.text = EXAMPLES[this.tab][name]; this.draft(); this.fill();
    });
    $('#codeErrGo').addEventListener('click', () => this.goLine(this.errLine()));
    // links that open a given script
    document.addEventListener('click', (e) => { const a = e.target.closest('a[data-tab]'); if (a) this.show(a.dataset.tab); });
    this.show(this.tab);
  },

  cur() { return this.buf[this.tab]; },
  isDirty() { const b = this.cur(); return b.text != null && b.saved != null && b.text !== b.saved; },
  draft() {
    const b = this.cur();
    if (b.saved != null && b.text !== b.saved) localStorage.setItem(`tink.code.${this.tab}`, b.text);
    else localStorage.removeItem(`tink.code.${this.tab}`);
  },

  show(w) {
    if (!this.buf[w]) w = 'lights';
    this.tab = w;
    localStorage.setItem('tink.codeTab', w);
    $$('#codeTab button').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.v === w)));
    const sel = $('#codeExample');
    sel.innerHTML = '<option value="">Load an example...</option>';
    Object.keys(EXAMPLES[w]).forEach((n) => { const o = document.createElement('option'); o.value = n; o.textContent = n; sel.appendChild(o); });
    $('#apiLights').hidden = w !== 'lights';
    $('#apiSensors').hidden = w !== 'sensors';
    $('#codeWhat').textContent = w === 'lights'
      ? 'Draws the NeoPixels when the light effect is Custom, and adds controls to the Lights page.'
      : 'Reads extra sensors on the I2C bus or a free pin. Values show up on the Status page.';
    this.fill();
    this.state();
  },

  fill() {
    const b = this.cur(), ta = $('#codeText');
    ta.value = b.text != null ? b.text : '';
    ta.placeholder = S.connected ? 'Loading the script from the rover...' : 'Connect to the rover to edit its scripts.';
    this.gutter(); this.dirty();
  },

  gutter() {
    const n = $('#codeText').value.split('\n').length;
    const g = $('#codeGutter');
    if (g.dataset.n !== String(n)) { g.textContent = Array.from({ length: n }, (_, i) => i + 1).join('\n'); g.dataset.n = n; }
    g.scrollTop = $('#codeText').scrollTop;
  },

  dirty() {
    const b = this.cur();
    $('#codeDirty').textContent = this.isDirty() ? 'Unsaved changes' : (b.saved != null ? 'Saved on the rover' : '');
    $('#codeRevert').disabled = !this.isDirty();
  },

  key(e) {
    const ta = e.target;
    if ((e.ctrlKey || e.metaKey) && e.key === 's') { e.preventDefault(); this.save(); return; }
    if (e.key === 'Tab' && !e.altKey && !e.ctrlKey && !e.metaKey) {
      e.preventDefault();
      const s = ta.selectionStart, v = ta.value;
      if (e.shiftKey) {
        const ls = v.lastIndexOf('\n', s - 1) + 1;
        if (v.slice(ls, ls + 2) === '  ') { ta.setRangeText('', ls, ls + 2, 'end'); ta.selectionStart = ta.selectionEnd = Math.max(ls, s - 2); }
      } else ta.setRangeText('  ', s, ta.selectionEnd, 'end');
      ta.dispatchEvent(new Event('input'));
    } else if (e.key === 'Enter' && !e.shiftKey) {
      // keep the indentation of the line above, one more after "then", "do", "function ..." and "else"
      e.preventDefault();
      const s = ta.selectionStart, v = ta.value;
      const line = v.slice(v.lastIndexOf('\n', s - 1) + 1, s);
      let ind = line.match(/^\s*/)[0];
      if (/(\bthen|\bdo|\belse|\brepeat|\bfunction\b.*\)|\{)\s*(--.*)?$/.test(line)) ind += '  ';
      ta.setRangeText(`\n${ind}`, s, ta.selectionEnd, 'end');
      ta.dispatchEvent(new Event('input'));
    }
  },

  save() {
    if (!S.connected) return toast('Connect to the rover first', 'w');
    const w = this.tab, text = $('#codeText').value;
    this.cur().text = text;
    // In pieces of at most ~380 JSON characters: the USB serial line buffer on the rover is 512 bytes.
    const cps = [...text];
    let i = 0, part = 0;
    do {
      let n = 300, piece;
      for (;;) { piece = cps.slice(i, i + n).join(''); if (JSON.stringify(piece).length <= 380 || n <= 16) break; n = Math.floor(n / 2); }
      i += n;
      send({ t: 'script', w, op: 'put', part: part++, last: i >= cps.length, src: piece });
    } while (i < cps.length);
    this.saving = { w, text };
    this.saveErr[w] = '';
    $('#codeSave').disabled = true;
    setTimeout(() => { $('#codeSave').disabled = false; }, 1500);
  },

  onAck(m) {
    if (!this.saving) { if (m.msg) toast(m.msg, m.ok ? 'i' : 'e'); return; }
    const { w, text } = this.saving;
    this.saving = null;
    $('#codeSave').disabled = false;
    if (m.ok) {
      this.buf[w].saved = text;
      if (this.buf[w].text === text) localStorage.removeItem(`tink.code.${w}`);
      toast(m.msg || 'Saved');
    } else {
      this.saveErr[w] = m.msg || 'Could not save';
      toast(`Not saved: ${this.saveErr[w]}`, 'e');
    }
    if (w === this.tab) { this.dirty(); this.state(); }
  },

  onSrc(m) {
    const w = m.w;
    if (!this.buf[w]) return;
    if (m.part === 0) this.incoming[w] = '';
    this.incoming[w] += m.src || '';
    if (!m.last) return;
    const b = this.buf[w], saved = this.incoming[w];
    const draft = localStorage.getItem(`tink.code.${w}`);
    const untouched = b.text == null || b.text === b.saved;
    b.saved = saved;
    if (untouched) b.text = draft != null && draft !== saved ? draft : (saved || STARTER[w]);
    if (w === this.tab) this.fill();
  },

  onConnect() {
    ['lights', 'sensors'].forEach((w) => send({ t: 'script', w, op: 'get' }));
  },

  errText() {
    const scr = S.tel && S.tel.scr, w = this.tab;
    if (this.saveErr[w]) return this.saveErr[w];
    const s = scr && scr[w === 'lights' ? 'l' : 's'];
    return s && s.st === 'err' ? s.err || 'error' : '';
  },
  errLine() { const m = /(?:^|\s|\]|lights|sensors):(\d+):/.exec(this.errText()); return m ? Number(m[1]) : 0; },

  goLine(n) {
    if (!n) return;
    const ta = $('#codeText'), lines = ta.value.split('\n');
    const start = lines.slice(0, n - 1).reduce((a, l) => a + l.length + 1, 0);
    ta.focus();
    ta.setSelectionRange(start, start + (lines[n - 1] || '').length);
    ta.scrollTop = Math.max(0, (n - 4) * parseFloat(getComputedStyle(ta).lineHeight));
  },

  state() {
    const scr = S.tel && S.tel.scr, w = this.tab;
    const s = scr && scr[w === 'lights' ? 'l' : 's'];
    const pill = $('#codeState');
    const st = s ? s.st : '';
    pill.textContent = { run: 'running', stop: 'stopped', err: 'stopped by an error' }[st] || '--';
    pill.className = `pill ${{ run: 'run', stop: 'idle', err: 'fault' }[st] || ''}`;
    const err = this.errText();
    $('#codeErr').hidden = !err;
    $('#codeErrText').textContent = err;
    $('#codeErrGo').hidden = !this.errLine();
    $('#codeRun').disabled = st === 'run';
    $('#codeStop').disabled = st !== 'run';
    if (w === 'lights' && st === 'run' && S.cfg && S.cfg.led.fx !== 'custom') {
      $('#codeWhat').innerHTML = 'Running. To see it, pick the <a href="#lights">Custom</a> light effect.';
    }
  },

  onDecl(m) {
    this.decl = { ver: m.ver, ui: m.ui || [], sensors: m.sensors || [] };
    renderLightUi();
    renderTilesLayout();
  },
};

/* custom light controls, declared by the lights script */
function renderLightUi() {
  const box = $('#lightUi'), list = code.decl.ui;
  box.innerHTML = '';
  list.forEach((u) => {
    const wrap = document.createElement('label');
    wrap.className = `field ui-${u.type}`;
    const name = document.createElement('span');
    name.textContent = u.label;
    if (u.type === 'slider') {
      const out = document.createElement('output'); out.className = 'num';
      const inp = document.createElement('input');
      Object.assign(inp, { type: 'range', min: u.min, max: u.max, step: u.step || 'any', value: u.v });
      const show = () => { out.textContent = +Number(inp.value).toFixed(3); };
      inp.addEventListener('input', () => { show(); send({ t: 'ui', id: u.id, v: Number(inp.value) }); });
      name.appendChild(out); wrap.append(name, inp); show();
    } else if (u.type === 'color') {
      const inp = document.createElement('input');
      Object.assign(inp, { type: 'color', value: u.v });
      inp.addEventListener('input', () => send({ t: 'ui', id: u.id, v: inp.value }));
      wrap.append(name, inp);
    } else if (u.type === 'toggle') {
      wrap.className = 'field check ui-toggle';
      const inp = document.createElement('input');
      Object.assign(inp, { type: 'checkbox', checked: !!u.v });
      inp.addEventListener('change', () => send({ t: 'ui', id: u.id, v: inp.checked }));
      wrap.append(inp, name);
    } else if (u.type === 'button') {
      const b = document.createElement('button');
      b.type = 'button'; b.textContent = u.label;
      b.addEventListener('click', () => send({ t: 'ui', id: u.id, v: true }));
      wrap.append(b);
    }
    box.appendChild(wrap);
  });
  lightsNote();
}

function lightsNote() {
  const scr = S.tel && S.tel.scr, l = scr && scr.l;
  let t = '';
  if (!l || l.st === 'stop') t = 'The lights script is not running. Until it runs, the strips show the status colours.';
  else if (l.st === 'err') t = `The lights script stopped with an error: ${l.err || ''}`;
  else if (!code.decl.ui.length) t = 'The lights script is running. Declare controls with ui.slider, ui.color, ui.toggle or ui.button and they appear here.';
  const n = $('#customLightsNote');
  n.textContent = t;
  n.classList.toggle('warn', !!(l && l.st === 'err'));
}

/* custom sensor tiles on the Status page */
function renderTilesLayout() {
  const box = $('#customTiles'), list = code.decl.sensors;
  box.hidden = !list.length;
  box.innerHTML = '';
  list.forEach((s) => {
    const d = document.createElement('div');
    d.className = 'tile';
    d.innerHTML = '<span class="lbl"></span><div><span class="num xl">--</span><span class="unit"></span></div><div class="tile-bar"><i></i></div>';
    $('.lbl', d).textContent = s.label;
    $('.unit', d).textContent = s.unit;
    $('.tile-bar', d).hidden = s.min == null || s.max == null;
    box.appendChild(d);
  });
}

function renderTiles(t) {
  const list = code.decl.sensors, v = (t.scr && t.scr.v) || [];
  $$('#customTiles .tile').forEach((d, i) => {
    const s = list[i], x = v[i];
    if (!s) return;
    const ok = x != null;
    $('.num', d).textContent = ok ? Number(x).toFixed(s.dp ?? 1) : '--';
    const warn = ok && ((s.lo != null && x < s.lo) || (s.hi != null && x > s.hi));
    d.classList.toggle('warn', warn);
    if (s.min != null && s.max != null) $('.tile-bar i', d).style.width = `${ok ? clamp((x - s.min) / (s.max - s.min), 0, 1) * 100 : 0}%`;
  });
}

/* ================================================================ network page */
function bars(rssi) {
  const n = rssi > -55 ? 4 : rssi > -67 ? 3 : rssi > -78 ? 2 : 1;
  return `<span class="bars" title="${rssi} dBm">${[1, 2, 3, 4].map((k) => `<i class="${k <= n ? 'on' : ''}"></i>`).join('')}</span>`;
}
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);

function renderNet(n) {
  if (!n) return;
  const st = { idle: 'Idle', scanning: 'Looking for saved networks', connecting: `Joining "${n.ssid}"`, online: 'Online', hotspot: 'Hosting its own network' }[n.state] || n.state;
  $('#nState').textContent = st;
  $('#nSsid').textContent = n.ip ? n.ssid : '--';
  $('#nIp').textContent = n.ip || n.apip || '--';
  $('#nRssi').innerHTML = n.rssi != null ? `${bars(n.rssi)} <span class="num">${n.rssi} dBm</span>` : '--';
  $('#nAp').textContent = n.ap ? `"${n.ap}" at ${n.apip}, ${n.cl} connected` : 'off';
  $('#nHost').textContent = n.host || '--';
}

function renderSaved() {
  const ul = $('#savedNets'), nets = (S.cfg && S.cfg.wifi.nets) || [];
  ul.innerHTML = nets.length ? '' : '<li class="empty">No saved networks. The rover will host its own.</li>';
  nets.forEach((n) => {
    const li = document.createElement('li');
    li.innerHTML = `${n.lock ? '<svg><use href="#i-lock"/></svg>' : '<svg></svg>'}<span class="ssid"></span><button type="button" class="ghost">Forget</button>`;
    $('.ssid', li).textContent = n.ssid;
    $('button', li).addEventListener('click', () => send({ t: 'wifi_forget', ssid: n.ssid }));
    ul.appendChild(li);
  });
}

let scanTimer = null;
function initNetwork() {
  $('#scanBtn').addEventListener('click', () => {
    $('#scanBtn').disabled = true; $('#scanBtn').textContent = 'Scanning...';
    send({ t: 'wifi_scan' });
    clearTimeout(scanTimer);
    scanTimer = setTimeout(() => { $('#scanBtn').disabled = false; $('#scanBtn').textContent = 'Scan'; }, 15000);
  });
  $('#joinOther').addEventListener('click', () => openJoin('', true));
  $('#joinCancel').addEventListener('click', () => { $('#joinForm').hidden = true; });
  $('#joinForm').addEventListener('submit', (e) => {
    e.preventDefault();
    const ssid = $('#joinSsid').value.trim();
    if (!ssid) return toast('Enter the network name', 'e');
    send({ t: 'wifi_connect', ssid, pass: $('#joinPass').value });
    $('#joinForm').hidden = true; $('#joinPass').value = '';
  });
  $('#apNow').addEventListener('click', () => send({ t: 'ap' }));
}

function openJoin(ssid, lock) {
  $('#joinForm').hidden = false;
  $('#joinSsid').value = ssid;
  $('#joinPass').closest('.field').hidden = !lock;
  (ssid ? $('#joinPass') : $('#joinSsid')).focus();
}

function renderScan(nets) {
  clearTimeout(scanTimer);
  $('#scanBtn').disabled = false; $('#scanBtn').textContent = 'Scan again';
  const ul = $('#scanList');
  ul.innerHTML = nets.length ? '' : '<li class="empty">No networks found.</li>';
  nets.forEach((n) => {
    const li = document.createElement('li');
    li.innerHTML = `${bars(n.rssi)}<span class="ssid">${esc(n.ssid)}</span>${n.lock ? '<svg><use href="#i-lock"/></svg>' : ''}${n.saved ? '<span class="tag">saved</span>' : ''}<span class="meta">ch ${n.ch}</span><button type="button" class="ghost">Join</button>`;
    $('button', li).addEventListener('click', () => {
      if (n.saved) send({ t: 'wifi_connect', ssid: n.ssid, pass: '' });
      else openJoin(n.ssid, n.lock);
    });
    ul.appendChild(li);
  });
}

/* ================================================================ system page */
function logLine(lvl, msg, ms) {
  const box = $('#console');
  const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 4;
  const d = document.createElement('div');
  d.className = `l ${lvl || 'i'}`;
  if (ms != null) { const t = document.createElement('span'); t.className = 't'; t.textContent = (ms / 1000).toFixed(1); d.appendChild(t); }
  d.append(msg);
  box.appendChild(d);
  while (box.children.length > 400) box.firstChild.remove();
  if (atBottom) box.scrollTop = box.scrollHeight;
}

function initSystem() {
  $('#cliForm').addEventListener('submit', (e) => {
    e.preventDefault();
    const line = $('#cliIn').value.trim();
    if (!line) return;
    logLine('me', `> ${line}`);
    send({ t: 'cli', line });
    $('#cliIn').value = '';
  });
  $('#rebootBtn').addEventListener('click', () => { if (confirm('Restart the rover? Motors stop.')) send({ t: 'reboot' }); });
  $('#factoryBtn').addEventListener('click', () => {
    if (confirm('Erase all settings, saved networks and IMU calibration, then restart?')) send({ t: 'factory' });
  });
  initOta();
}

/* ================================================================ firmware update (OTA) */
function initOta() {
  const file = $('#otaFile'), btn = $('#otaBtn'), bar = $('#otaBar'), msg = $('#otaMsg');
  let busy = false;
  const ready = () => { btn.disabled = busy || !file.files.length; };
  file.addEventListener('change', ready);
  btn.addEventListener('click', () => {
    const f = file.files[0];
    if (!f) return;
    if (S.kind !== 'ws') { toast('Firmware updates go over Wi-Fi. Connect to the rover over Wi-Fi first.', 'w'); return; }
    if (!confirm(`Flash ${f.name} (${(f.size / 1024).toFixed(0)} kB)? The motors are disarmed and the rover restarts.`)) return;
    busy = true; ready(); file.disabled = true;
    bar.hidden = false; bar.value = 0;
    msg.textContent = 'Uploading...';
    const done = (ok, text) => {
      busy = false; file.disabled = false; ready();
      msg.textContent = text;
      toast(text, ok ? 'i' : 'e');
      if (!ok) bar.hidden = true;
    };
    const body = new FormData();
    body.append('firmware', f, f.name);
    const x = new XMLHttpRequest();
    x.open('POST', `http://${S.link.host}/api/ota`);
    x.upload.onprogress = (e) => {
      if (!e.lengthComputable) return;
      bar.value = e.loaded / e.total;
      msg.textContent = e.loaded < e.total ? `${Math.round(100 * e.loaded / e.total)} %` : 'Writing...';
    };
    x.onload = () => {
      let r = {};
      try { r = JSON.parse(x.responseText); } catch { /* not JSON */ }
      if (x.status === 200 && r.ok) {
        bar.value = 1;
        file.value = '';
        done(true, 'Updated. The rover is restarting...');
      } else done(false, `Update failed: ${r.error || `HTTP ${x.status}`}`);
    };
    x.onerror = () => done(false, 'Update failed: the upload was cut off. The old firmware keeps running.');
    x.send(body);
  });
}

/* ================================================================ setup page */
function initSetup() {
  const adv = $('#advToggle');
  const apply = () => { document.body.classList.toggle('show-adv', adv.checked); localStorage.setItem('tink.adv', adv.checked ? '1' : ''); };
  adv.checked = !!localStorage.getItem('tink.adv');
  adv.addEventListener('change', apply);
  apply();
  // remember which sections are open
  $$('.sect').forEach((d) => {
    const k = `tink.open.${d.id}`, v = localStorage.getItem(k);
    if (v != null) d.open = v === '1';
    d.addEventListener('toggle', () => { localStorage.setItem(k, d.open ? '1' : '0'); requestAnimationFrame(() => charts.forEach((ch) => { ch.dirty = true; })); });
  });
  // the hold-to-arm button on the Drive page works like the one in the header
  const big = $('#armBtn'), small = $('#armInline');
  ['pointerdown', 'pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => small.addEventListener(ev, (e) => {
    big.dispatchEvent(new PointerEvent(ev, e));
    small.classList.toggle('holding', ev === 'pointerdown');
  }));
  small.addEventListener('contextmenu', (e) => e.preventDefault());
}

/* ================================================================ toasts */
function toast(msg, lvl = 'i') {
  const t = document.createElement('div');
  t.className = `toast ${lvl}`;
  t.textContent = msg;
  $('#toasts').appendChild(t);
  setTimeout(() => t.remove(), lvl === 'e' ? 6000 : 3500);
  while ($('#toasts').children.length > 4) $('#toasts').firstChild.remove();
}

/* ================================================================ frame loop */
const views = [];
let powerSpark, gyroChart, accChart, magChart, pwrChart;

function frame(ts) {
  attitude.step();
  const q = attitude.q();
  views.forEach((v) => v.draw(q));
  if (telDirty) { telDirty = false; renderTelemetry(); }
  charts.forEach((c) => c.draw());
  lights.draw(ts / 1000);
  requestAnimationFrame(frame);
}

function init() {
  initMotors();
  views.push(new View3D($('#ovView')));
  powerSpark = new Chart($('#ovPowerSpark'), ['--trace'], { n: 300, sym: false, min: 0.5, fill: true });
  gyroChart = new Chart($('#gyroChart'), ['--ax-x', '--ax-y', '--ax-z'], { min: 20 });
  accChart = new Chart($('#accChart'), ['--ax-x', '--ax-y', '--ax-z'], { min: 1 });
  magChart = new Chart($('#magChart'), ['--ax-x', '--ax-y', '--ax-z'], { min: 30 });
  pwrChart = new Chart($('#pwrChart'), ['--trace', '#f5a400'], { sym: false, min: 0.2 });
  pwrChart.labels = [['A', 2], ['V', 2]];
  drive.init();
  initNav();
  initBindings();
  initSafety();
  initSensors();
  initPorts();
  initNetwork();
  initSystem();
  initSetup();
  code.init();
  initConnect();
  window.addEventListener('resize', () => views.forEach((v) => v.resize()));
  requestAnimationFrame(frame);
}

init();
