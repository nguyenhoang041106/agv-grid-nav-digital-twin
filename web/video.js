// The camera-measured runs. The numbers are written by simulation/video/report.py;
// this file only shows them.
import * as D from "./draw.js";

const $ = (id) => document.getElementById(id);
const MEASURED = "#257de0", TWIN = "#f47230";
const cm = (x, digits = 1) => (x === null ? "" : x.toFixed(digits));
const signed = (x) => (Math.round(x) > 0 ? "+" : "") + Math.round(x);
const name = (id) => id.split("_")[0] + " take " + id.match(/_t(\d+)$/)[1];
const turns = (list) => list.map((a) => Math.abs(Math.round(a)) + "\u00b0").join(", ");

let data = null, current = "M0_nobox_t1", track = null;

export async function show(id) {
  current = id;
  if (!data) return;
  const run = data.runs[id];
  track = null;
  for (const tr of $("v-rows").children) tr.classList.toggle("now", tr.dataset.id === id);
  if (!run) {
    $("v-note").textContent = "No video of this run. Pick one in the table below.";
    return;
  }
  const drives = run.xt_rms !== null;
  $("v-note").textContent = drives
    ? `${name(id)}: cross-track ${cm(run.xt_rms)} cm RMS, ${cm(run.xt_max)} cm at most. ` +
      `The robot stopped ${cm(run.end_cm)} cm from where the twin did, heading ${signed(run.end_heading_deg)}\u00b0 apart.`
    : `${name(id)}: the robot only turns here, so there is no path to compare. ` +
      `Turns measured ${turns(run.turns_deg)}; twin ${turns(run.twin_turns_deg)}. ` +
      `End heading ${signed(run.end_heading_deg)}\u00b0 apart.`;
  const loaded = await fetch(`video/tracks/${id}.json`).then((r) => r.json());
  if (current === id) track = loaded;
}

function line(v, points, color, width, dash = []) {
  const g = v.g;
  g.strokeStyle = color;
  g.lineWidth = width;
  g.lineCap = g.lineJoin = "round";
  g.setLineDash(dash);
  g.beginPath();
  points.forEach(([x, y], i) => g[i ? "lineTo" : "moveTo"](v.X(x), v.Y(y)));
  g.stroke();
  g.setLineDash([]);
}

export function draw() {
  if (!data) return;
  const v = D.view($("v-canvas"), 3, 3, 30), g = v.g;
  g.clearRect(0, 0, v.w, v.h);
  g.fillStyle = "#f7f5ef";
  g.fillRect(0, 0, v.w, v.h);
  // the tape where the camera found it, not an ideal square
  const n = data.summary.tape_nodes_cm;
  for (const row of n) line(v, row, "#d9d8d4", 4.5 * v.k);
  for (let c = 0; c < n[0].length; c++) line(v, n.map((row) => row[c]), "#d9d8d4", 4.5 * v.k);
  if (!track) return;
  const measured = track.measured.map((p) => [p[1], p[2]]);
  line(v, track.twin_path, TWIN, 3, [8, 6]);
  line(v, measured, MEASURED, 2);
  const [x, y] = measured[measured.length - 1];
  g.fillStyle = MEASURED;
  g.beginPath();
  g.arc(v.X(x), v.Y(y), 5, 0, 2 * Math.PI);
  g.fill();
}

function row(id, run) {
  const tr = document.createElement("tr");
  tr.dataset.id = id;
  const pick = document.createElement("button");
  pick.textContent = name(id);
  pick.onclick = () => show(id);
  tr.appendChild(document.createElement("td")).appendChild(pick);
  const drives = run.xt_rms !== null;
  for (const cell of [drives ? cm(run.xt_rms) : "turns only", cm(run.xt_max), cm(run.time_max), cm(run.end_cm), signed(run.end_heading_deg)])
    tr.appendChild(document.createElement("td")).textContent = cell;
  return tr;
}

export async function load() {
  try {
    data = await fetch("video/metrics.json").then((r) => r.json());
  } catch {
    $("v-summary").textContent = "The video results could not be loaded.";
    return;
  }
  const s = data.summary, t = s.tracker.hand_points;
  $("v-summary").textContent =
    `${s.cross_track.runs} driving runs filmed: the twin's path is ${cm(s.cross_track.rms_cm)} cm RMS ` +
    `from the real one (${cm(s.cross_track.mean_cm)} cm mean, ${cm(s.cross_track.max_cm)} cm at most).`;
  $("v-accuracy").textContent =
    `Tracking error: ${cm(t.rms_cm, 2)} cm RMS, ${cm(t.max_cm, 2)} cm at most, against ${t.points} points read by eye. ` +
    `All ${s.usable} of ${s.videos} videos were usable.`;
  $("v-rows").replaceChildren(...Object.entries(data.runs).map(([id, run]) => row(id, run)));
  show(current);
}
