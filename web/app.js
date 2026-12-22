import * as D from "./draw.js";
import * as video from "./video.js";

const $ = (id) => document.getElementById(id);
const HEADINGS = { F: "drive forward", L: "turn left", R: "turn right", U: "turn around" };
const STATES = { IDLE: "waiting", SONAR: "checking ahead", FOLLOW: "following the line", TURN_BLIND: "turning",
  TURN_SEARCH: "looking for the line", CREEP: "creeping onto the node", SETTLE: "settling", FAULT: "stopped by a fault", CRASH: "crashed", LOST: "lost the line", WRONG_NODE: "on the wrong node", FALSE_NO_PATH: "gave up", ARRIVED: "arrived", NO_PATH: "no path" };
const OUTCOMES = { ARRIVED: "Arrived at the goal.", NO_PATH: "No path: the boxes cut the goal off.",
  FALSE_NO_PATH: "Gave up although a path exists (a false sonar echo).", CRASH: "Crashed into a box.",
  LOST: "Lost the line.", WRONG_NODE: "Stopped on the wrong node." };
const nodeText = (n) => `(${n[0]},${n[1]})`;

// ---------------------------------------------------------------- Python
const worker = new Worker("worker.js", { type: "module" });
const waiting = new Map();
let nextId = 0, pyReady = false;
const latest = {};

// Latest request of one channel wins; older replies are dropped.
function ask(fn, args = {}, channel = fn) {
  const id = ++nextId;
  latest[channel] = id;
  return new Promise((resolve) => {
    waiting.set(id, (result) => latest[channel] === id && resolve(result));
    worker.postMessage({ id, fn, args });
  });
}

function engineFailed() {
  $("engine").textContent = "Python could not load. Showing a recorded run.";
  $("c-summary").textContent = "The comparison needs Python, which could not load. Reload the page to retry.";
}
worker.onerror = engineFailed;
worker.onmessage = ({ data }) => {
  if (data.type === "failed") return engineFailed();
  if (data.type === "ready") {
    pyReady = true;
    $("engine").textContent = "Python running in your browser";
    document.querySelectorAll(".need-py").forEach((e) => (e.disabled = false));
    loadRuns();
    loadFleetList();
    return;
  }
  const done = waiting.get(data.id);
  waiting.delete(data.id);
  if (done) done(data.result);
};
document.querySelectorAll(".need-py").forEach((e) => (e.disabled = true));

// ---------------------------------------------------------------- playback
function player(playButton) {
  const p = { t: 0, length: 0, speed: 1, playing: true,
    load(length) { p.t = 0; p.length = length; p.set(true); },
    set(on) { p.playing = on; $(playButton).textContent = on ? "Pause" : "Play"; },
    tick(dt) { if (p.playing) p.t = Math.min(p.length, p.t + dt * p.speed); if (p.playing && p.t >= p.length) p.set(false); } };
  $(playButton).onclick = () => { if (!p.playing && p.t >= p.length) p.t = 0; p.set(!p.playing); };
  return p;
}

// Pose between two samples, so playback stays smooth at any speed.
function pose(frames, t, dt) {
  const i = Math.min(frames.length - 1, Math.floor(t / dt));
  const a = frames[i], b = frames[Math.min(frames.length - 1, i + 1)];
  const u = Math.min(1, t / dt - i);
  return { i, f: a, x: a[0] + (b[0] - a[0]) * u, y: a[1] + (b[1] - a[1]) * u, th: a[2] + (b[2] - a[2]) * u };
}
const lastEvent = (m, kind, i) => {
  let found = null;
  for (const e of m.events) { if (e[0] > i) break; if (e[1] === kind) found = e[2]; }
  return found;
};

// ---------------------------------------------------------------- Drive
const drive = { m: null, boxes: [[1, 0]], seed: 0, p: player("d-play"), logged: -1 };
for (const id of ["d-rows", "d-cols"]) {
  for (let n = 2; n <= 5; n++) $(id).add(new Option(n, n));
  $(id).value = 3;
}
const gridSize = () => [Number($("d-rows").value), Number($("d-cols").value)];

function show(mission) {
  drive.m = mission;
  drive.logged = -1;
  drive.p.load((mission.frames.length - 1) * mission.dt);
}

// Short notices have their own line: #d-msg is rewritten on every frame.
let noteTimer;
function note(text) {
  $("d-note").textContent = text;
  clearTimeout(noteTimer);
  noteTimer = setTimeout(() => ($("d-note").textContent = ""), 4000);
}

async function run() {
  const [rows, cols] = gridSize();
  drive.boxes = drive.boxes.filter(([r, c]) => r < rows && c < cols);
  const m = await ask("drive", { rows, cols, obstacles: drive.boxes, noise: Number($("d-noise").value), seed: drive.seed });
  if (m.error) { note(m.error); return; }
  show(m);
}

fetch("default.json").then((r) => r.json()).then((m) => { if (!drive.m) show(m); });

$("drive-canvas").addEventListener("click", (ev) => {
  if (!pyReady || !drive.m) { note("Still loading Python, one moment."); return; }
  const rect = ev.target.getBoundingClientRect();
  const [rows, cols] = gridSize();
  const v = D.view(ev.target, rows, cols, drive.m.spacing);
  const n = v.toNode(ev.clientX - rect.left, ev.clientY - rect.top);
  if (!n) return;
  if (n[0] === 0 && n[1] === 0) { note("The robot starts there."); return; }
  const at = drive.boxes.findIndex((b) => b[0] === n[0] && b[1] === n[1]);
  if (at >= 0) drive.boxes.splice(at, 1); else drive.boxes.push(n);
  run();
});
for (const id of ["d-rows", "d-cols", "d-noise"]) $(id).onchange = run;
$("d-speed").onchange = () => (drive.p.speed = Number($("d-speed").value));
$("d-restart").onclick = () => drive.p.load(drive.p.length);
$("d-clear").onclick = () => { drive.boxes = []; run(); };
$("d-seed").onclick = () => { drive.seed++; if ($("d-noise").value === "0") $("d-noise").value = "1"; run(); };
$("d-random").onclick = () => {
  const [rows, cols] = gridSize();
  const nodes = [];
  for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) if (r || c) nodes.push([r, c]);
  nodes.sort(() => Math.random() - 0.5);
  drive.boxes = nodes.slice(0, Math.max(1, Math.round(nodes.length * 0.22)));
  run();
};

function drawDrive() {
  const m = drive.m;
  if (!m) return;
  const s = pose(m.frames, drive.p.t, m.dt);
  const v = D.view($("drive-canvas"), m.rows, m.cols, m.spacing);
  D.floor(v, m.robot.tape, m.robot.overhang);
  const plan = lastEvent(m, "path", s.i) || [];
  D.path(v, plan);
  D.label(v, m.start, "start");
  D.label(v, m.goal, "goal", "#2f9e44");
  m.obstacles.forEach((n) => D.box(v, n, m.robot.box));
  (lastEvent(m, "belief", s.i) || []).forEach((n) => D.ring(v, n));
  D.robot(v, m.robot, s.x, s.y, s.th, s.f[3], s.f[5], s.f[6]);

  $("d-time").textContent = `${drive.p.t.toFixed(1)} s`;
  $("d-state").textContent = STATES[s.f[4]] || s.f[4];
  $("d-sonar").textContent = s.f[5] === null ? "" : s.f[5] > 900 ? "no echo" : `${s.f[5].toFixed(1)} cm${s.f[6] ? ", BLOCKED" : ""}`;
  $("d-plan").textContent = plan.map(nodeText).join(" > ");
  const done = lastEvent(m, "done", s.i);
  $("d-msg").textContent = done ? OUTCOMES[done] || done : "";
  writeLog(m, s.i);
}

function writeLog(m, i) {
  const lines = m.events.filter((e) => e[0] <= i && (e[1] === "cmd" || e[1] === "sonar"));
  if (lines.length === drive.logged) return;
  drive.logged = lines.length;
  $("d-log").replaceChildren(...lines.map((e) => {
    const li = document.createElement("li");
    li.textContent = e[1] === "cmd" ? HEADINGS[e[2]]
      : `sonar ${nodeText(e[2][0])}: ${e[2][1] ? "BLOCKED, replanning" : "clear"}`;
    return li;
  }));
  $("d-log").scrollTop = $("d-log").scrollHeight;
}

// ---------------------------------------------------------------- Real vs twin
const cmp = { c: null, p: player("c-play") };

async function loadRuns() {
  const runs = await ask("list_runs");
  if (runs.error) { $("c-summary").textContent = runs.error; return; }
  const same = runs.filter((r) => r.same).length;
  $("c-summary").textContent = `${same} of ${runs.length} recorded robot runs: the twin predicted the same actions and the same result.`;
  for (const r of runs) $("c-run").add(new Option(r.label, r.id));
  if (runs.some((r) => r.id === "runA_box_1_0")) $("c-run").value = "runA_box_1_0";
  loadRun();
}

async function loadRun() {
  const c = await ask("compare_run", { id: $("c-run").value });
  if (c.error) { $("c-verdict").textContent = c.error; return; }
  cmp.c = c;
  const length = (m) => (m.frames.length - 1) * m.dt;
  cmp.p.load(Math.max(length(c.real), length(c.twin)));
  $("c-verdict").textContent = c.verdict;
  $("c-real-t").textContent = `${c.real.duration.toFixed(2)} s`;
  $("c-twin-t").textContent = `${c.twin.duration.toFixed(2)} s`;
  $("c-rows").replaceChildren(...c.rows.map((row) => {
    const tr = document.createElement("tr");
    for (const cell of row) tr.appendChild(document.createElement("td")).textContent = cell;
    return tr;
  }));
}
$("c-run").onchange = () => { loadRun(); video.show($("c-run").value); };
video.load();
$("c-restart").onclick = () => cmp.p.load(cmp.p.length);

function drawCompare() {
  if (!cmp.c) return;
  for (const [id, m] of [["c-real", cmp.c.real], ["c-twin", cmp.c.twin]]) {
    const s = pose(m.frames, cmp.p.t, m.dt);
    const v = D.view($(id), m.rows, m.cols, m.spacing);
    D.floor(v, m.robot.tape, m.robot.overhang);
    D.label(v, m.start, "start");
    D.label(v, m.goal, "goal", "#2f9e44");
    m.obstacles.forEach((n) => D.box(v, n, m.robot.box));
    D.robot(v, m.robot, s.x, s.y, s.th, s.f[3], s.f[5], s.f[6]);
  }
  // highlight the row of the action the real robot is doing
  let spent = 0, now = cmp.c.rows.length - 1;
  for (let i = 0; i < cmp.c.rows.length; i++) {
    spent += Number(cmp.c.rows[i][3]) || 0;
    if (cmp.p.t < spent) { now = i; break; }
  }
  [...$("c-rows").children].forEach((tr, i) => tr.classList.toggle("now", i === now));
}

// ---------------------------------------------------------------- Fleet
const flt = { f: null, presets: [], p: player("f-play"), robot: null };
flt.p.speed = 3;

async function loadFleetList() {
  const presets = await ask("fleet_presets");
  if (presets.error) return;
  flt.presets = presets;
  for (const p of presets) $("f-name").add(new Option(p.name, p.name));
  $("f-name").value = "small warehouse";
  chooseScenario();
}
function chooseScenario() {
  const p = flt.presets.find((x) => x.name === $("f-name").value);
  $("f-n").replaceChildren();
  for (let n = p.min_n; n <= p.max_n; n++) $("f-n").add(new Option(n, n));
  $("f-n").value = p.n;
  runFleet();
}
async function runFleet() {
  const f = await ask("fleet", { name: $("f-name").value, n: Number($("f-n").value), planner: $("f-planner").value, seed: 0 });
  if (f.error) { $("f-note").textContent = f.error; return; }
  flt.f = f;
  flt.p.load((f.frames[0].length - 1) * f.dt);
  $("f-note").textContent = f.note;
}
$("f-name").onchange = chooseScenario;
$("f-n").onchange = $("f-planner").onchange = runFleet;
$("f-speed").onchange = () => (flt.p.speed = Number($("f-speed").value));
$("f-restart").onclick = () => flt.p.load(flt.p.length);

// Robot dimensions come from Python with every mission; reuse the first one.
const fleetRobot = () => drive.m && drive.m.robot;

function drawFleet() {
  const f = flt.f, rb = fleetRobot();
  if (!f || !rb) return;
  const v = D.view($("fleet-canvas"), f.rows, f.cols, f.spacing);
  D.floor(v, rb.tape, rb.overhang);
  f.pickups.forEach((n) => D.label(v, n, "pick", "#1c7ed6"));
  f.drops.forEach((n) => D.label(v, n, "drop", "#2f9e44"));
  f.goals.forEach((g, a) => g && D.label(v, g, `goal ${a + 1}`, D.FLEET_COLORS[a], 0.27));
  f.known.forEach((n) => D.box(v, n, 16, "#868e96", "#495057"));
  f.hidden.forEach((n) => D.box(v, n, rb.box));
  const i = Math.floor(flt.p.t / f.dt);
  let tick = f.ticks[0][1];
  for (const [at, data] of f.ticks) { if (at > i) break; tick = data; }
  tick.paths.forEach((nodes, a) => D.path(v, nodes, D.FLEET_COLORS[a], 0.9, (a - (f.frames.length - 1) / 2) * 0.9));
  f.frames.forEach((frames, a) => {
    const s = pose(frames, flt.p.t, f.dt);
    D.robot(v, rb, s.x, s.y, s.th, -1, null, 0, D.FLEET_COLORS[a]);
    v.g.fillStyle = "#fff";
    v.g.font = `700 ${Math.max(10, 4 * v.k)}px system-ui, sans-serif`;
    v.g.textAlign = "center";
    v.g.textBaseline = "middle";
    v.g.fillText(a + 1, v.X(s.x - 4 * Math.cos(s.th)), v.Y(s.y - 4 * Math.sin(s.th)));
  });
  const ended = flt.p.t >= flt.p.length, r = f.result;
  $("f-time").textContent = `${flt.p.t.toFixed(1)} s`;
  $("f-jobs").textContent = tick.jobs === null ? "none in this scenario" : `${ended ? r.jobs_done : tick.jobs_done} of ${tick.jobs}`;
  $("f-result").textContent = ended ? `${r.status}, ${r.collisions} collisions, ${r.deadlocks} deadlocks` : "running";
  const items = $("f-robots");
  while (items.children.length > f.frames.length) items.lastChild.remove();
  while (items.children.length < f.frames.length) items.appendChild(document.createElement("li"));
  tick.labels.forEach((text, a) => {
    items.children[a].style.setProperty("--c", D.FLEET_COLORS[a]);
    items.children[a].textContent = `Robot ${a + 1}: ${text.toLowerCase().replace("_", " ")}`;
  });
}

// ---------------------------------------------------------------- tabs, loop
const tabs = { drive: [drive.p, drawDrive], compare: [cmp.p, () => { drawCompare(); video.draw(); }], fleet: [flt.p, drawFleet] };
let tab = "drive";
function openTab(name) {
  tab = tabs[name] ? name : "drive";
  for (const key in tabs) $(key).hidden = key !== tab;
  document.querySelectorAll("nav button").forEach((b) => b.setAttribute("aria-selected", b.dataset.tab === tab));
}
document.querySelectorAll("nav button").forEach((b) => (b.onclick = () => { history.replaceState(null, "", "#" + b.dataset.tab); openTab(b.dataset.tab); }));
window.addEventListener("hashchange", () => openTab(location.hash.slice(1)));
openTab(location.hash.slice(1));

let before = performance.now();
(function frame(now) {
  const dt = Math.min(0.1, Math.max(0, (now - before) / 1000));
  before = now;
  const [p, draw] = tabs[tab];
  p.tick(dt);
  draw();
  requestAnimationFrame(frame);
})(before);
