#!/usr/bin/env python3
"""Builds a self-contained 3D viewer page from a recorded flight.

Everything is inlined, so the page opens straight from the filesystem with no
server and no network request of any kind. Reading the trajectory over XHR was
the obvious alternative and it does not work: browsers block it for file://
pages under the same-origin policy, and asking someone to start a web server
before they can look at a picture is a poor trade.

Attitude is not recorded in the trajectory, only position. The tilt shown is
reconstructed by differentiating the flown path twice: for a quadrotor the
thrust axis must point along m*(a + g), so the body tilt follows from the
acceleration. The page says so, because a reconstructed attitude is not a
measured one.

Reads   results/wall_traj.npy, results/wall_plan.npy, results/tick_us.npy
Writes  results/viewer_ortho.html

Superseded by results/viewer.html, which is a real WebGL view built by
sim/make_flight_json.py plus a hand-written three.js page. This one is kept
because it needs nothing but a browser and no external script.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = os.path.join(HERE, "results")

# Scene, taken from sim/quadrotor_render_wall.xml so the two always agree.
WALLS = [
    {"pos": [0.0, -2.75, 1.5], "size": [0.25, 3.25, 1.5]},
    {"pos": [0.0, 3.75, 1.5], "size": [0.25, 2.25, 1.5]},
]
PAD = {"pos": [3.0, 2.0, 0.004], "r": 0.35}
GAP = [0.5, 1.5]          # the opening in the wall, y range
ARM = 0.080               # centre to rotor, metres
ROTOR_R = 0.0635
# The aircraft is 0.23 m across and the scene is 12 m wide, so at true scale it
# lands on about ten screen pixels. Drawn 3x oversize so the attitude is
# visible; the page says so, and the path it flies is not scaled.
VIS_SCALE = 3.0
FRAMES = 900              # animation samples; the full path is still drawn


def tilt_from_path(p, dt):
    """Body tilt (roll, pitch) implied by the acceleration along the path."""
    v = np.gradient(p, dt, axis=0)
    a = np.gradient(v, dt, axis=0)
    # Smooth: double differentiation of a logged path is noisy, and the tilt is
    # for display. 31 samples at 1 kHz is 31 ms, well inside the attitude loop.
    k = 31
    ker = np.ones(k) / k
    for i in range(3):
        a[:, i] = np.convolve(a[:, i], ker, mode="same")
    thrust = a + np.array([0.0, 0.0, 9.81])
    n = np.linalg.norm(thrust, axis=1, keepdims=True)
    n[n < 1e-6] = 1e-6
    t = thrust / n
    pitch = np.arcsin(np.clip(t[:, 0], -1.0, 1.0))
    roll = np.arcsin(np.clip(-t[:, 1] / np.cos(pitch).clip(1e-6), -1.0, 1.0))
    return roll, pitch


def main():
    traj = np.load(os.path.join(RESULTS, "wall_traj.npy"))
    plan = np.load(os.path.join(RESULTS, "wall_plan.npy"))
    ticks = np.load(os.path.join(RESULTS, "tick_us.npy"))

    n = traj.shape[0]
    dt = 0.001
    roll, pitch = tilt_from_path(traj, dt)
    speed = np.linalg.norm(np.gradient(traj, dt, axis=0), axis=1)

    idx = np.linspace(0, n - 1, min(FRAMES, n)).astype(int)
    frames = [
        [
            round(float(traj[i, 0]), 4),
            round(float(traj[i, 1]), 4),
            round(float(traj[i, 2]), 4),
            round(float(roll[i]), 4),
            round(float(pitch[i]), 4),
            round(float(speed[i]), 3),
            round(float(i * dt), 3),
        ]
        for i in idx
    ]

    # Full path, thinned only enough to keep the file small. 1 in 8 of a 1 kHz
    # log is a point every 8 mm at 1 m/s, far below one screen pixel.
    path = [[round(float(c), 4) for c in traj[i]] for i in range(0, n, 8)]

    data = {
        "frames": frames,
        "path": path,
        "plan": [[round(float(c), 4) for c in w] for w in plan],
        "walls": WALLS,
        "pad": PAD,
        "gap": GAP,
        "arm": ARM * VIS_SCALE,
        "rotor": ROTOR_R * VIS_SCALE,
        "vis_scale": VIS_SCALE,
        "body": [0.045 * VIS_SCALE, 0.035 * VIS_SCALE, 0.022 * VIS_SCALE],
        "stats": {
            "duration": round(float((n - 1) * dt), 2),
            "samples": int(n),
            "tick_med": round(float(np.median(ticks)), 3),
            "tick_p999": round(float(np.percentile(ticks, 99.9)), 3),
            "tick_max": round(float(ticks.max()), 3),
            "speed_max": round(float(speed.max()), 2),
            "waypoints": int(plan.shape[0]),
        },
    }

    html = TEMPLATE.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    out = os.path.join(RESULTS, "viewer_ortho.html")
    with open(out, "w") as f:
        f.write(html)
    print(f"  wrote {out}  ({os.path.getsize(out)/1e3:.0f} kB)")
    print(f"  {len(frames)} animation frames, {len(path)} path points")


TEMPLATE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>PX-1 flight replay</title>
<style>
  :root {
    --bg:#15171b; --panel:#1c1f24; --line:#2a2e35; --ink:#e6e8ec;
    --dim:#9aa0ab; --accent:#5b9dd9; --warn:#d9a441; --path:#6fcf97;
  }
  * { box-sizing:border-box; }
  body {
    margin:0; background:var(--bg); color:var(--ink);
    font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",Helvetica,Arial,sans-serif;
    padding:24px 16px;
  }
  .wrap { max-width:860px; margin:0 auto; }
  h1 { font-size:20px; margin:0 0 4px; font-weight:600; }
  .sub { color:var(--dim); margin:0 0 20px; }
  .bar { display:flex; align-items:center; gap:14px; margin-bottom:16px; flex-wrap:wrap; }
  button {
    background:var(--panel); color:var(--ink); border:1px solid var(--line);
    border-radius:7px; padding:9px 16px; font:inherit; cursor:pointer;
  }
  button:hover { border-color:var(--accent); }
  input[type=range] { flex:1; min-width:160px; accent-color:var(--accent); }
  .t { color:var(--dim); font-variant-numeric:tabular-nums; min-width:72px; }
  .card { background:var(--panel); border:1px solid var(--line); border-radius:11px; padding:16px; margin-bottom:16px; }
  .card h2 { font-size:11px; letter-spacing:.09em; text-transform:uppercase; color:var(--dim); margin:0 0 12px; font-weight:600; }
  canvas { width:100%; display:block; border-radius:8px; background:#0f1114; cursor:grab; touch-action:none; }
  canvas:active { cursor:grabbing; }
  .legend { display:flex; gap:16px; flex-wrap:wrap; margin-top:12px; color:var(--dim); font-size:13px; }
  .legend span { display:flex; align-items:center; gap:6px; }
  .sw { width:11px; height:11px; border-radius:3px; display:inline-block; }
  .hint { color:var(--dim); font-size:13px; margin-top:6px; }
  table { width:100%; border-collapse:collapse; }
  td { padding:6px 0; border-bottom:1px solid var(--line); }
  td:last-child { text-align:right; font-variant-numeric:tabular-nums; }
  tr:last-child td { border-bottom:none; }
  .note { color:var(--dim); font-size:13px; margin:0; }
  @media (max-width:560px) { body { padding:16px; } }
</style>
</head>
<body>
<div class="wrap">
  <h1>PX-1 &mdash; flight replay</h1>
  <p class="sub">The firmware flies itself around a wall, through a 1 m gap, to a landing pad. Rendered from the logged trajectory.</p>

  <div class="bar">
    <button id="play">Play</button>
    <input type="range" id="scrub" min="0" value="0" step="1">
    <span class="t" id="clock">0.00 s</span>
  </div>

  <div class="card">
    <h2>The flight</h2>
    <canvas id="c"></canvas>
    <div class="legend">
      <span><i class="sw" style="background:#e6e8ec"></i>aircraft</span>
      <span><i class="sw" style="background:#6fcf97"></i>flown path</span>
      <span><i class="sw" style="background:#d9a441"></i>planned waypoints</span>
      <span><i class="sw" style="background:#6b7280"></i>wall</span>
      <span><i class="sw" style="background:#5b9dd9"></i>landing pad</span>
    </div>
    <p class="hint">Drag to orbit, scroll to zoom.</p>
  </div>

  <div class="card">
    <h2>State</h2>
    <table>
      <tr><td>time</td><td id="s-t">0.00 s</td></tr>
      <tr><td>position (x, y, z)</td><td id="s-p">&mdash;</td></tr>
      <tr><td>speed</td><td id="s-v">&mdash;</td></tr>
      <tr><td>tilt (roll, pitch)</td><td id="s-a">&mdash;</td></tr>
    </table>
  </div>

  <div class="card">
    <h2>Measured over the run</h2>
    <table id="stats"></table>
    <p class="note" style="margin-top:12px">The aircraft is drawn 3&times; oversize, or it would be ten pixels wide against a 12 m scene. Its path is at true scale. Attitude is not in the trajectory log, only position. The tilt drawn here is reconstructed by differentiating the flown path twice, since a quadrotor's thrust axis must point along <em>m</em>(<em>a</em>&nbsp;+&nbsp;<em>g</em>). It is a reconstruction, not a measurement. Everything in this table was measured.</p>
  </div>
</div>

<script>
const D = __DATA__;

/* ---------- camera ---------- */
let az = -0.42, el = 0.88, dist = 9.0;
const target = [0.2, 1.1, 0.9];

const cv = document.getElementById('c');
const ctx = cv.getContext('2d');
let W = 0, H = 0, S = 1;

function resize() {
  const dpr = window.devicePixelRatio || 1;
  W = cv.clientWidth;
  H = Math.max(300, Math.min(520, Math.round(W * 0.62)));
  cv.style.height = H + 'px';
  cv.width = Math.round(W * dpr);
  cv.height = Math.round(H * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  S = Math.min(W, H) / dist;
  draw();
}

/* World is z-up. Project to screen with an orbiting orthographic camera:
   orthographic keeps parallel lines parallel, which makes a box read as a box
   without a vanishing point fighting the grid. */
function proj(p) {
  const x = p[0] - target[0], y = p[1] - target[1], z = p[2] - target[2];
  const ca = Math.cos(az), sa = Math.sin(az);
  const xr = x * ca - y * sa;
  const yr = x * sa + y * ca;
  const ce = Math.cos(el), se = Math.sin(el);
  const depth = yr * ce + z * se;      // toward the camera
  const up = -yr * se + z * ce;
  return [W / 2 + xr * S, H / 2 - up * S, depth];
}

/* ---------- scene geometry ---------- */
function boxFaces(pos, size) {
  const [px, py, pz] = pos, [sx, sy, sz] = size;
  const v = [];
  for (const dz of [-1, 1]) for (const dy of [-1, 1]) for (const dx of [-1, 1])
    v.push([px + dx * sx, py + dy * sy, pz + dz * sz]);
  // index order matches the dx fastest, then dy, then dz loop above
  const q = [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]];
  return q.map(f => f.map(i => v[i]));
}

const walls = [];
for (const w of D.walls) for (const f of boxFaces(w.pos, w.size)) walls.push(f);

function rot(r, p, v) {
  // roll about x, then pitch about y; yaw is not reconstructed
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p);
  let [x, y, z] = v;
  let y1 = y * cr - z * sr, z1 = y * sr + z * cr;
  let x2 = x * cp + z1 * sp, z2 = -x * sp + z1 * cp;
  return [x2, y1, z2];
}

function quadParts(f) {
  const pos = [f[0], f[1], f[2]], r = f[3], p = f[4];
  const put = v => { const w = rot(r, p, v); return [pos[0] + w[0], pos[1] + w[1], pos[2] + w[2]]; };
  const a = D.arm;
  const arms = [[a,-a],[a,a],[-a,a],[-a,-a]].map(([dx,dy]) => [put([0,0,0]), put([dx,dy,0])]);
  const discs = [[a,-a],[a,a],[-a,a],[-a,-a]].map(([dx,dy]) => {
    const pts = [];
    for (let i = 0; i < 16; i++) {
      const t = i / 16 * Math.PI * 2;
      pts.push(put([dx + Math.cos(t) * D.rotor, dy + Math.sin(t) * D.rotor, 0.015 * D.vis_scale]));
    }
    return pts;
  });
  const body = boxFaces([0,0,0], D.body).map(face => face.map(v => put(v)));
  return { arms, discs, body, centre: put([0,0,0]) };
}

/* ---------- drawing ---------- */
let k = 0;

function poly(pts, fill, stroke, lw) {
  ctx.beginPath();
  pts.forEach((p, i) => { const q = proj(p); i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
  ctx.closePath();
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw || 1; ctx.stroke(); }
}

function line(pts, stroke, lw, dash) {
  ctx.save();
  if (dash) ctx.setLineDash(dash);
  ctx.beginPath();
  pts.forEach((p, i) => { const q = proj(p); i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
  ctx.strokeStyle = stroke; ctx.lineWidth = lw || 1; ctx.stroke();
  ctx.restore();
}

function draw() {
  ctx.clearRect(0, 0, W, H);

  // ground grid
  for (let g = -6; g <= 6; g += 1) {
    const e = g % 3 === 0 ? '#2b3038' : '#20242a';
    line([[g, -6, 0], [g, 6, 0]], e, 1);
    line([[-6, g, 0], [6, g, 0]], e, 1);
  }

  // landing pad
  const pad = [];
  for (let i = 0; i < 48; i++) {
    const t = i / 48 * Math.PI * 2;
    pad.push([D.pad.pos[0] + Math.cos(t) * D.pad.r, D.pad.pos[1] + Math.sin(t) * D.pad.r, 0.01]);
  }
  poly(pad, 'rgba(91,157,217,0.22)', 'rgba(91,157,217,0.75)', 1.5);

  const f = D.frames[k];
  const q = quadParts(f);

  // everything depth-sorted together so the aircraft can pass behind the wall
  const items = [];
  for (const face of walls)
    items.push({ d: face.reduce((s, p) => s + proj(p)[2], 0) / face.length,
                 fn: () => poly(face, 'rgba(104,112,128,0.80)', 'rgba(140,150,168,0.55)', 1) });
  for (const face of q.body)
    items.push({ d: face.reduce((s, p) => s + proj(p)[2], 0) / face.length + 0.02,
                 fn: () => poly(face, '#e6e8ec', '#aeb4bf', 1) });
  items.sort((a, b) => a.d - b.d);

  // flown path up to now, then the rest faintly
  const upto = Math.max(2, Math.round(D.path.length * (k / (D.frames.length - 1))));
  line(D.path, 'rgba(111,207,151,0.40)', 1.5);
  line(D.path.slice(0, upto), '#6fcf97', 2.6);

  // planned waypoints
  line(D.plan, 'rgba(217,164,65,0.85)', 1.5, [6, 5]);
  for (const w of D.plan) {
    const p = proj(w);
    ctx.beginPath(); ctx.arc(p[0], p[1], 3.5, 0, Math.PI * 2);
    ctx.fillStyle = '#d9a441'; ctx.fill();
  }

  for (const it of items) it.fn();

  // arms and rotor discs on top of the body
  for (const a of q.arms) line(a, '#9aa0ab', 2);
  for (const d of q.discs) poly(d, 'rgba(91,157,217,0.33)', 'rgba(91,157,217,0.85)', 1.2);

  // shadow on the ground, so height reads
  const sh = [];
  for (let i = 0; i < 20; i++) {
    const t = i / 20 * Math.PI * 2;
    sh.push([f[0] + Math.cos(t) * 0.11 * D.vis_scale, f[1] + Math.sin(t) * 0.11 * D.vis_scale, 0.005]);
  }
  poly(sh, 'rgba(0,0,0,0.38)', null);

  // readouts
  document.getElementById('clock').textContent = f[6].toFixed(2) + ' s';
  document.getElementById('s-t').textContent = f[6].toFixed(2) + ' s';
  document.getElementById('s-p').textContent =
    f[0].toFixed(2) + ', ' + f[1].toFixed(2) + ', ' + f[2].toFixed(2) + ' m';
  document.getElementById('s-v').textContent = f[5].toFixed(2) + ' m/s';
  document.getElementById('s-a').textContent =
    (f[3] * 57.2958).toFixed(1) + '°, ' + (f[4] * 57.2958).toFixed(1) + '°';
}

/* ---------- interaction ---------- */
const scrub = document.getElementById('scrub');
scrub.max = D.frames.length - 1;
scrub.addEventListener('input', () => { k = +scrub.value; draw(); });

let playing = false, last = 0;
const btn = document.getElementById('play');
btn.addEventListener('click', () => {
  playing = !playing;
  btn.textContent = playing ? 'Pause' : 'Play';
  if (playing) { if (k >= D.frames.length - 1) k = 0; last = performance.now(); requestAnimationFrame(step); }
});
function step(now) {
  if (!playing) return;
  const dtms = now - last; last = now;
  const perFrame = (D.stats.duration * 1000) / D.frames.length;
  k = Math.min(D.frames.length - 1, k + Math.max(1, Math.round(dtms / perFrame)));
  scrub.value = k;
  draw();
  if (k >= D.frames.length - 1) { playing = false; btn.textContent = 'Play'; return; }
  requestAnimationFrame(step);
}

let drag = null;
cv.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; cv.setPointerCapture(e.pointerId); });
cv.addEventListener('pointermove', e => {
  if (!drag) return;
  az -= (e.clientX - drag[0]) * 0.008;
  el = Math.max(0.05, Math.min(1.45, el + (e.clientY - drag[1]) * 0.006));
  drag = [e.clientX, e.clientY];
  draw();
});
cv.addEventListener('pointerup', e => { drag = null; });
cv.addEventListener('wheel', e => {
  e.preventDefault();
  dist = Math.max(3, Math.min(30, dist * (1 + Math.sign(e.deltaY) * 0.1)));
  S = Math.min(W, H) / dist;
  draw();
}, { passive: false });

/* ---------- stats table ---------- */
const rows = [
  ['flight duration', D.stats.duration + ' s'],
  ['logged samples', D.stats.samples.toLocaleString() + ' at 1 kHz'],
  ['planned waypoints after shortcutting', D.stats.waypoints],
  ['peak speed', D.stats.speed_max + ' m/s'],
  ['control tick, median', D.stats.tick_med + ' µs'],
  ['control tick, 99.9th percentile', D.stats.tick_p999 + ' µs'],
  ['control tick, worst', D.stats.tick_max + ' µs of a 1000 µs budget'],
];
document.getElementById('stats').innerHTML =
  rows.map(r => '<tr><td>' + r[0] + '</td><td>' + r[1] + '</td></tr>').join('');

window.addEventListener('resize', resize);
resize();
</script>
</body>
</html>
"""

if __name__ == "__main__":
    sys.exit(main())
