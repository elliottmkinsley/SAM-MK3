import { connectBluetooth, MODE, MODE_NAMES, Robot } from "./protocol.js";

const $ = (id) => document.getElementById(id);
const MOCK = new URLSearchParams(location.search).has("mock");

// Two gaits, each with its own presets, slider ranges and saved settings.
const TROT = 0, CRAWL = 1;
const PRESETS = {
  [TROT]: {
    Safe: { cycle_ms: 600, lift_deg: 28, fwd_deg: 20, back_deg: 10, duty: 0.60 },
    Fast: { cycle_ms: 440, lift_deg: 30, fwd_deg: 22, back_deg: 14, duty: 0.56 },
    Max:  { cycle_ms: 360, lift_deg: 32, fwd_deg: 25, back_deg: 18, duty: 0.52 },
  },
  [CRAWL]: {
    Steady: { cycle_ms: 1700, lift_deg: 24, fwd_deg: 14, back_deg: 10, duty: 0.82 },
    Normal: { cycle_ms: 1400, lift_deg: 25, fwd_deg: 16, back_deg: 12, duty: 0.80 },
    Quick:  { cycle_ms: 1100, lift_deg: 26, fwd_deg: 18, back_deg: 14, duty: 0.78 },
  },
};
const FIELDS = {
  [TROT]: [
    { key: "cycle_ms", label: "Cycle", min: 250, max: 1200, step: 10, fmt: (v) => `${v} ms` },
    { key: "lift_deg", label: "Lift", min: 0, max: 35, step: 1, fmt: (v) => `${v}°` },
    { key: "fwd_deg", label: "Reach fwd", min: 0, max: 25, step: 1, fmt: (v) => `${v}°` },
    { key: "back_deg", label: "Push back", min: 0, max: 40, step: 1, fmt: (v) => `${v}°` },
    { key: "duty", label: "Stance duty", min: 0.5, max: 0.75, step: 0.01, fmt: (v) => Number(v).toFixed(2) },
  ],
  [CRAWL]: [
    { key: "cycle_ms", label: "Cycle", min: 600, max: 2000, step: 20, fmt: (v) => `${v} ms` },
    { key: "lift_deg", label: "Lift", min: 0, max: 35, step: 1, fmt: (v) => `${v}°` },
    { key: "fwd_deg", label: "Reach fwd", min: 0, max: 25, step: 1, fmt: (v) => `${v}°` },
    { key: "back_deg", label: "Push back", min: 0, max: 40, step: 1, fmt: (v) => `${v}°` },
    { key: "duty", label: "Stance duty", min: 0.75, max: 0.9, step: 0.01, fmt: (v) => Number(v).toFixed(2) },
  ],
};
const KIND_HINT = {
  [TROT]: "Diagonal legs move together. Faster.",
  [CRAWL]: "Four-beat walk: back-left, front-left, back-right, front-right. Three feet always down: steadier, more natural.",
};
let kind = TROT;
let gaitVals = { ...PRESETS[TROT].Fast };

let robot = null;
let link = null;
let mode = null;
let driving = false;
let pollTimer = null;
let reconnectingNow = false;
let userClosed = false;

// ---------------------------------------------------------------- UI bits
let toastTimer = null;
function toast(msg, isErr = false) {
  const t = $("toast");
  t.textContent = msg;
  t.classList.toggle("err", isErr);
  t.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { t.hidden = true; }, isErr ? 4500 : 2200);
}

function setConnectedUI(on, name = "") {
  document.querySelectorAll(".needs-link").forEach((b) => { b.disabled = !on; });
  $("bootSeg").classList.toggle("disabled", !on);
  $("joy").classList.toggle("disabled", !on);
  $("connectBtn").textContent = on ? "Disconnect" : "Connect";
  $("connectBtn").classList.toggle("primary", !on);
  $("linkText").textContent = on ? `Connected · ${name}` : (MOCK ? "Practice mode (no robot)" : "Not connected");
  if (!on) { $("modePill").textContent = "—"; $("modePill").classList.remove("live"); $("tiltText").textContent = ""; }
}

function showMode(m) {
  mode = m;
  $("modePill").textContent = MODE_NAMES[m] ?? `Mode ${m}`;
  $("modePill").classList.add("live");
}

async function run(label, fn) {
  if (!robot) { toast("Connect to the robot first", true); return; }
  try {
    const r = await fn();
    if (label) toast(label);
    return r;
  } catch (e) {
    toast(`${label ? label.replace(/[.…]$/, "") + ": " : ""}${e.message}`, true);
  }
}

// ---------------------------------------------------------- connection
async function connect() {
  if (robot) { userClosed = true; link.close(); return; }
  try {
    $("connectBtn").disabled = true;
    $("linkText").textContent = "Pick “Automoton” in the list…";
    if (MOCK) {
      const { connectMock } = await import("./mock.js");
      link = await connectMock(linkEvents);
    } else {
      link = await connectBluetooth(linkEvents);
    }
    $("linkText").textContent = "Connecting…";
    robot = new Robot(link);
    await robot.ping();
    setConnectedUI(true, link.name);
    toast("Connected");
    await loadFromRobot(true);
    try { highlightBoot(await robot.getBoot()); } catch (_) { /* older firmware */ }
    if (MOCK) window.link = link;   // console: link.simulateDrop()
    pollTimer = setInterval(poll, 1500);
    poll();
  } catch (e) {
    robot = null;
    if (link) { try { link.close(); } catch (_) {} }
    link = null;
    setConnectedUI(false);
    if (e.name !== "NotFoundError") toast(e.message, true);   // NotFoundError = user cancelled picker
  } finally {
    $("connectBtn").disabled = false;
  }
}

// The Bluetooth link reconnects by itself after a dropout (protocol.js).
const linkEvents = {
  reconnecting(n, max) {
    reconnectingNow = true;
    $("linkText").textContent = `Signal lost · reconnecting (${n}/${max})…`;
    $("linkText").classList.add("warn");
  },
  reconnected() {
    reconnectingNow = false;
    $("linkText").classList.remove("warn");
    $("linkText").textContent = `Connected · ${link ? link.name : ""}`;
    toast("Reconnected");
    poll();
  },
  lost() { onDisconnected(); },
};

function onDisconnected() {
  if (!robot && !link) return;
  clearInterval(pollTimer);
  robot = null; link = null; driving = false; reconnectingNow = false;
  $("linkText").classList.remove("warn");
  setConnectedUI(false);
  if (userClosed) toast("Disconnected");
  else toast("Lost the robot. Move closer and tap Connect.", true);
  userClosed = false;
}

async function poll() {
  if (!robot || driving || reconnectingNow) return;
  try {
    const s = await robot.status();
    showMode(s.mode);
    $("tiltText").textContent = `pitch ${fmtTilt(s.pitch)}  roll ${fmtTilt(s.roll)}`;
  } catch (_) { /* a missed poll is fine */ }
}
const fmtTilt = (v) => `${v >= 0 ? "+" : "−"}${Math.abs(v).toFixed(1)}°`;

// -------------------------------------------------------------- driving
async function setMode(m, label) {
  const ok = await run(label, () => robot.setMode(m));
  if (ok) showMode(m === MODE.AUTO_FOLLOW ? MODE.STAND : m);
  return ok;
}

async function walk() {
  if (await setMode(MODE.FAST_TROT)) {
    await run("Walking", () => robot.setDrive(1, 0));
  }
}

async function stop() {
  if (!robot) return;
  try { await robot.setDrive(0, 0); } catch (_) { /* not trotting */ }
  setTimeout(() => setMode(MODE.STAND, "Stopped"), 650);
}

// Joystick: hold & drag. Up = forward, sideways = turn. Release = stop.
const joy = $("joy"), knob = $("knob");
let pending = null, sending = false, lastSent = 0;

async function pumpDrive() {
  if (sending || !pending || !robot) return;
  sending = true;
  const [spd, trn] = pending; pending = null;
  try { await robot.setDrive(spd, trn); lastSent = performance.now(); } catch (_) { /* next one */ }
  sending = false;
  if (pending) setTimeout(pumpDrive, Math.max(0, 90 - (performance.now() - lastSent)));
}

function queueDrive(spd, trn) {
  pending = [spd, trn];
  pumpDrive();
}

function knobTo(x, y) { knob.style.transform = `translate(calc(-50% + ${x}px), calc(-50% + ${y}px))`; }

joy.addEventListener("pointerdown", async (e) => {
  if (!robot) return;
  joy.setPointerCapture(e.pointerId);
  joy.classList.add("active");
  driving = true;
  if (mode !== MODE.FAST_TROT) {
    try { await robot.setMode(MODE.FAST_TROT); showMode(MODE.FAST_TROT); } catch (err) { toast(err.message, true); }
  }
  moveJoy(e);
});
joy.addEventListener("pointermove", (e) => { if (driving) moveJoy(e); });
const endJoy = () => {
  if (!driving) return;
  driving = false;
  joy.classList.remove("active");
  knobTo(0, 0);
  queueDrive(0, 0);
};
joy.addEventListener("pointerup", endJoy);
joy.addEventListener("pointercancel", endJoy);
joy.addEventListener("lostpointercapture", endJoy);

function moveJoy(e) {
  const r = joy.getBoundingClientRect();
  const R = r.width * 0.36;
  let dx = e.clientX - (r.left + r.width / 2);
  let dy = e.clientY - (r.top + r.height / 2);
  const d = Math.hypot(dx, dy);
  if (d > R) { dx *= R / d; dy *= R / d; }
  knobTo(dx, dy);
  let spd = -dy / R, trn = dx / R;
  if (Math.abs(spd) < 0.12) spd = 0;
  if (Math.abs(trn) < 0.12) trn = 0;
  queueDrive(+spd.toFixed(2), +trn.toFixed(2));
}

// ----------------------------------------------------------------- gait
function buildGaitUI() {
  document.querySelectorAll("#kindSeg button").forEach((b) => b.classList.toggle("on", Number(b.dataset.kind) === kind));
  $("kindHint").textContent = KIND_HINT[kind];
  const seg = $("presetSeg");
  seg.innerHTML = "";
  for (const name of Object.keys(PRESETS[kind])) {
    const b = document.createElement("button");
    b.dataset.preset = name; b.textContent = name;
    b.addEventListener("click", () => {
      gaitVals = { ...PRESETS[kind][name] };
      buildGaitUI();
      scheduleGaitPush();
    });
    seg.appendChild(b);
  }
  const host = $("sliders");
  host.innerHTML = "";
  for (const f of FIELDS[kind]) {
    const row = document.createElement("div");
    row.className = "slider";
    row.innerHTML = `<label for="s_${f.key}">${f.label}</label>
      <input id="s_${f.key}" type="range" min="${f.min}" max="${f.max}" step="${f.step}">
      <output></output>`;
    const input = row.querySelector("input"), out = row.querySelector("output");
    input.value = gaitVals[f.key];
    out.textContent = f.fmt(input.value);
    input.addEventListener("input", () => {
      gaitVals[f.key] = Number(input.value);
      out.textContent = f.fmt(input.value);
      highlightPreset(matchPreset());
      updateEstimate();
      scheduleGaitPush();
    });
    host.appendChild(row);
  }
  highlightPreset(matchPreset());
  updateEstimate();
}

function updateEstimate() {
  const p = gaitVals;
  const stepsPerCycle = kind === CRAWL ? 4 : 2;
  const steps = stepsPerCycle * 1000 / p.cycle_ms;
  const swing = (1 - p.duty) * p.cycle_ms;
  const need = (p.fwd_deg + p.back_deg) / (0.75 * swing / 1000);
  const el = $("estimate");
  el.classList.toggle("warn", need > 375);
  el.textContent = `≈ ${steps.toFixed(1)} steps/s · stride ${p.fwd_deg + p.back_deg}° · servo ${need.toFixed(0)}°/s`
    + (need > 375 ? " · faster than MG996R can follow" : "");
}

let gaitTimer = null;
function scheduleGaitPush() {
  clearTimeout(gaitTimer);
  gaitTimer = setTimeout(() => { if (robot) run(null, () => robot.setTrot(gaitVals, false)); }, 300);
}

function highlightPreset(name) {
  document.querySelectorAll("#presetSeg button").forEach((b) => b.classList.toggle("on", b.dataset.preset === name));
}

function matchPreset() {
  for (const [n, q] of Object.entries(PRESETS[kind])) {
    if (Object.keys(q).every((k) => Math.abs(q[k] - gaitVals[k]) < 0.011)) return n;
  }
  return null;
}

function roundGait(p) {
  return { cycle_ms: p.cycle_ms, lift_deg: Math.round(p.lift_deg), fwd_deg: Math.round(p.fwd_deg),
    back_deg: Math.round(p.back_deg), duty: Math.round(p.duty * 100) / 100 };
}

async function loadFromRobot(silent = false) {
  const ok = await run(silent ? null : "Loaded gait from robot", async () => {
    try { kind = await robot.getGait(); } catch (_) { kind = TROT; }   // older firmware: trot only
    gaitVals = roundGait(await robot.getTrot());
    return true;
  });
  if (ok) buildGaitUI();
}

async function switchKind(k) {
  if (k === kind) return;
  if (!robot) { kind = k; gaitVals = { ...PRESETS[k][k === CRAWL ? "Normal" : "Fast"] }; buildGaitUI(); return; }
  try {
    await robot.setGait(k, false);
    kind = k;
    gaitVals = roundGait(await robot.getTrot());   // that gait's own settings
    buildGaitUI();
    toast(k === CRAWL ? "Crawl gait" : "Trot gait");
  } catch (e) {
    toast(e.message.includes("bad mode") ? "Stop the robot first, then switch gait" : e.message, true);
  }
}

// ------------------------------------------------------------ power-on
function highlightBoot(v) {
  document.querySelectorAll("#bootSeg button").forEach((b) => b.classList.toggle("on", Number(b.dataset.boot) === v));
}

// ---------------------------------------------------------------- wire up
buildGaitUI();
setConnectedUI(false);

$("connectBtn").addEventListener("click", connect);
$("walkBtn").addEventListener("click", walk);
$("stopBtn").addEventListener("click", stop);
$("standBtn").addEventListener("click", () => setMode(MODE.STAND, "Standing"));
$("homeBtn").addEventListener("click", () => setMode(MODE.HOME, "Resting"));
const ACTION_TOAST = {
  [MODE.SPIN_CW]: "Spinning clockwise", [MODE.SPIN_CCW]: "Spinning counter-clockwise",
  [MODE.SHAKE]: "Shake!", [MODE.SIT]: "Sit", [MODE.DEMO_SEEK]: "Demo 1 starts in 3 s",
  [MODE.DEMO_TRICKS]: "Demo 2 starts in 3 s", [MODE.AUTO_FOLLOW]: "Tracking: looking for the iPad",
  [MODE.SEARCH]: "Quick search", [MODE.BALANCE]: "Balance: hold on…",
};
document.querySelectorAll(".actions [data-mode]").forEach((b) => b.addEventListener("click", () => {
  const m = Number(b.dataset.mode);
  setMode(m, ACTION_TOAST[m]);
}));
document.querySelectorAll("#kindSeg button").forEach((b) => b.addEventListener("click", () => switchKind(Number(b.dataset.kind))));
$("saveBtn").addEventListener("click", () => run("Gait saved to robot", async () => {
  await robot.setTrot(gaitVals, true);          // saves this gait's settings
  try { await robot.setGait(kind, true); } catch (_) { /* older firmware */ }
  return true;
}));
$("loadBtn").addEventListener("click", () => loadFromRobot(false));


document.querySelectorAll("#bootSeg button").forEach((b) => b.addEventListener("click", async () => {
  const v = Number(b.dataset.boot);
  if (await run(`Power-on set to ${b.textContent}`, () => robot.setBoot(v))) highlightBoot(v);
}));

if (MOCK) $("modeHint").textContent = "Practice mode: a pretend robot answers. Remove ?mock=1 from the address for the real one.";
else if (!navigator.bluetooth) $("modeHint").textContent = "This browser has no Bluetooth. On iPad, open this page in the free “Bluefy” app.";
