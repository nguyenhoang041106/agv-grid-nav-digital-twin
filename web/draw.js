// Canvas drawing only. Every number comes from the Python side.
const C = {
  floor: "#f7f5ef", tape: "#1d1d1f", box: "#c08a4e", boxEdge: "#7a5128", body: "#2b6cb0",
  wheel: "#111", path: "#f08c00", belief: "#d9480f", ir: "#ffd43b", irOff: "#adb5bd",
  hit: "rgba(224,49,49,.28)", clear: "rgba(12,166,120,.22)", ink: "#495057",
};
export const FLEET_COLORS = ["#2b6cb0", "#e8590c", "#2f9e44", "#9c36b5", "#c92a2a", "#0b7285"];

// Fit the canvas to its CSS width and return world (cm) -> pixel helpers.
export function view(canvas, rows, cols, spacing) {
  const margin = 0.55 * spacing;
  const wcm = (cols - 1) * spacing + 2 * margin;
  const hcm = (rows - 1) * spacing + 2 * margin;
  const cssW = canvas.parentElement.clientWidth;
  const maxH = Math.max(260, Math.min(window.innerHeight * 0.68, 640));
  const k = Math.min(cssW / wcm, maxH / hcm);
  const dpr = window.devicePixelRatio || 1;
  const w = Math.round(wcm * k), h = Math.round(hcm * k);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    canvas.style.width = w + "px";
    canvas.style.height = h + "px";
  }
  const g = canvas.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const X = (cm) => (cm + margin) * k, Y = (cm) => (cm + margin) * k;
  const node = (n) => [X(n[1] * spacing), Y(n[0] * spacing)];
  const toNode = (px, py) => {
    const r = Math.round((py / k - margin) / spacing), c = Math.round((px / k - margin) / spacing);
    return r >= 0 && r < rows && c >= 0 && c < cols ? [r, c] : null;
  };
  return { g, k, X, Y, node, toNode, w, h, rows, cols, spacing };
}

export function floor(v, tape = 5, overhang = 2.5) {
  const { g, k, X, Y, rows, cols, spacing } = v;
  g.fillStyle = C.floor;
  g.fillRect(0, 0, v.w, v.h);
  g.fillStyle = C.tape;
  const W = (cols - 1) * spacing, H = (rows - 1) * spacing;
  for (let r = 0; r < rows; r++)
    g.fillRect(X(-overhang), Y(r * spacing - tape / 2), (W + 2 * overhang) * k, tape * k);
  for (let c = 0; c < cols; c++)
    g.fillRect(X(c * spacing - tape / 2), Y(-overhang), tape * k, (H + 2 * overhang) * k);
}

export function box(v, n, size = 8, color = C.box, edge = C.boxEdge) {
  const [x, y] = v.node(n), s = size * v.k;
  v.g.fillStyle = color;
  v.g.fillRect(x - s / 2, y - s / 2, s, s);
  v.g.lineWidth = 2;
  v.g.strokeStyle = edge;
  v.g.strokeRect(x - s / 2, y - s / 2, s, s);
}

export function label(v, n, text, color = C.ink, dy = -0.27) {
  const [x, y] = v.node(n);
  const size = Math.max(11, 3.6 * v.k);
  v.g.font = `600 ${size}px system-ui, sans-serif`;
  v.g.textAlign = "center";
  v.g.textBaseline = "middle";
  v.g.fillStyle = color;
  v.g.fillText(text, x + 0.27 * v.spacing * v.k, y + dy * v.spacing * v.k);
}

export function ring(v, n, color = C.belief) {
  const [x, y] = v.node(n);
  v.g.strokeStyle = color;
  v.g.lineWidth = 3;
  v.g.setLineDash([6, 4]);
  v.g.beginPath();
  v.g.arc(x, y, 7.5 * v.k, 0, 2 * Math.PI);
  v.g.stroke();
  v.g.setLineDash([]);
}

export function path(v, nodes, color = C.path, width = 1.3, offset = 0) {
  if (nodes.length < 2) return;
  const g = v.g;
  g.strokeStyle = color;
  g.lineWidth = width * v.k;
  g.lineCap = g.lineJoin = "round";
  g.setLineDash([2.6 * v.k, 2.6 * v.k]);
  g.beginPath();
  nodes.forEach((n, i) => {
    const [x, y] = v.node(n);
    g[i ? "lineTo" : "moveTo"](x + offset * v.k, y + offset * v.k);
  });
  g.stroke();
  g.setLineDash([]);
}

export function robot(v, rb, x, y, th, bits = -1, cm = null, hit = 0, color = C.body) {
  const { g, k } = v;
  g.save();
  g.translate(v.X(x), v.Y(y));
  g.rotate(th);
  g.scale(k, k);                       // from here on: cm, +x = forward
  if (cm !== null) {
    const a = (rb.sonar_half_deg * Math.PI) / 180;
    g.fillStyle = hit ? C.hit : C.clear;
    g.beginPath();
    g.moveTo(rb.sonar_ahead, 0);
    g.arc(rb.sonar_ahead, 0, Math.min(cm, 45), -a, a);
    g.fill();
  }
  g.fillStyle = C.wheel;
  for (const s of [-1, 1])
    g.fillRect(-rb.wheel_d / 2, (s * rb.track) / 2 - rb.wheel_w / 2, rb.wheel_d, rb.wheel_w);
  g.fillStyle = color;
  g.globalAlpha = 0.92;
  g.beginPath();
  g.roundRect(-rb.rear, -rb.width / 2 + rb.wheel_w, rb.rear + rb.front, rb.width - 2 * rb.wheel_w, 2);
  g.fill();
  g.globalAlpha = 1;
  g.fillStyle = "#fff";                // nose arrow
  g.beginPath();
  g.moveTo(2.6, 0);
  g.lineTo(-1.6, -2.4);
  g.lineTo(-1.6, 2.4);
  g.fill();
  const mid = (rb.ir_count - 1) / 2;
  for (let i = 0; i < rb.ir_count; i++) {
    g.fillStyle = bits >= 0 && (bits >> i) & 1 ? C.ir : C.irOff;
    g.beginPath();
    g.arc(rb.sensor_ahead, (i - mid) * rb.ir_pitch, 0.85, 0, 2 * Math.PI);
    g.fill();
  }
  g.restore();
}
