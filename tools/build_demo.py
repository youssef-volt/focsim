"""Build demo/index.html: one self-contained page, no server, no network calls.

The page runs demo/engine.js, which is the same discrete loop the Python package runs
(tools/parity_check.py proves it). Everything it shows is a simulation.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from focsim import motor as motor_mod  # noqa: E402

PRESETS = {name: motor_mod.EXAMPLES[name] for name in motor_mod.EXAMPLES}

CSS = """
:root { color-scheme: dark; }
* { box-sizing: border-box; }
body { background:#0d1117; color:#e6edf3; margin:0; padding:26px 20px 60px;
       font:15px/1.55 -apple-system,"Segoe UI",Roboto,Helvetica,Arial,sans-serif; }
.wrap { max-width:1080px; margin:0 auto; }
h1 { font-size:24px; margin:0 0 4px; letter-spacing:.2px; }
p.sub { color:#9aa7b4; margin:0 0 20px; max-width:70ch; }
.grid { display:grid; grid-template-columns:repeat(4,1fr); gap:10px; margin:18px 0; }
.card { background:#161b22; border:1px solid #232a33; border-radius:10px; padding:12px 14px; }
.card .k { color:#8b98a5; font-size:11px; text-transform:uppercase; letter-spacing:.06em; }
.card .v { font-size:22px; font-variant-numeric:tabular-nums; }
.panel { display:grid; grid-template-columns:290px 1fr; gap:18px; align-items:start; margin-top:6px; }
.controls { background:#161b22; border:1px solid #232a33; border-radius:10px; padding:14px; }
label { display:block; font-size:12px; color:#8b98a5; margin:12px 0 4px; }
select, input[type=range] { width:100%; }
select { background:#0d1117; color:#e6edf3; border:1px solid #2c3540; border-radius:7px; padding:7px 8px; font:14px inherit; }
.row { display:flex; justify-content:space-between; font-size:13px; color:#c9d1d9; font-variant-numeric:tabular-nums; }
canvas { width:100%; height:260px; background:#11161d; border:1px solid #232a33; border-radius:10px; display:block; }
h2 { font-size:13px; text-transform:uppercase; letter-spacing:.08em; color:#8b98a5; margin:26px 0 10px; }
table { width:100%; border-collapse:collapse; font-variant-numeric:tabular-nums; }
th,td { text-align:left; padding:7px 8px; border-bottom:1px solid #232a33; font-size:13.5px; }
th { color:#8b98a5; font-weight:600; }
.pill { display:inline-block; padding:2px 9px; border-radius:999px; font-size:11.5px;
        background:#2a1f0c; color:#e8c07d; border:1px solid #7a5410; }
.note { color:#8b98a5; font-size:12.5px; margin-top:8px; }
.bad { color:#ff8f6b; }
.good { color:#7ee2a8; }
"""

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>focsim</title>
<style>__CSS__</style></head>
<body><div class="wrap">
<h1>focsim</h1>
<p class="sub">Design a field-oriented-control current loop and a speed loop, then watch what the
transport delay and the voltage limit do to the step response. <span class="pill">all simulated</span>
No motor, drive or bench was involved, and the motor parameters are example sets, not measurements.</p>

<div class="grid">
  <div class="card"><div class="k">Kp</div><div class="v" id="kp">-</div></div>
  <div class="card"><div class="k">Ki</div><div class="v" id="ki">-</div></div>
  <div class="card"><div class="k">phase margin</div><div class="v" id="pm">-</div></div>
  <div class="card"><div class="k">rise 10-90</div><div class="v" id="rise">-</div></div>
  <div class="card"><div class="k">d-axis current, no control then decoupled</div><div class="v" id="idx">-</div></div>
</div>

<div class="panel">
  <div class="controls">
    <label for="motor">motor</label>
    <select id="motor"></select>

    <label for="bw">current-loop bandwidth</label>
    <input id="bw" type="range" min="100" max="2500" step="25" value="1000">
    <div class="row"><span>100 Hz</span><span id="bwv">1000 Hz</span></div>

    <label for="delay">transport delay (control periods at 20 kHz)</label>
    <input id="delay" type="range" min="0" max="3" step="1" value="2">
    <div class="row"><span>0</span><span id="delayv">2</span></div>

    <label for="load">load torque step (N m)</label>
    <input id="load" type="range" min="0" max="0.1" step="0.005" value="0.02">
    <div class="row"><span>0</span><span id="loadv">0.020</span></div>

    <label for="we">electrical frequency, as a share of the bus ceiling</label>
    <input id="we" type="range" min="0" max="100" step="5" value="75">
    <div class="row"><span>0</span><span id="wev">75%</span></div>

    <div class="note" id="idxnote"></div>
    <div class="note" id="sat"></div>
  </div>
  <div>
    <h2>current step, 0 to 5 A</h2>
    <canvas id="c1" width="1400" height="520"></canvas>
    <div class="note" id="c1n"></div>
    <h2>speed step to 100 rad/s, then a load step at 150 ms</h2>
    <canvas id="c2" width="1400" height="520"></canvas>
    <div class="note" id="c2n"></div>
  </div>
</div>

<h2>the three example motors at their design bandwidth</h2>
<table id="tbl">
<tr><th>motor</th><th>R (mOhm)</th><th>L (uH)</th><th>ke</th><th>Vdc</th><th>bandwidth</th>
<th>Kp</th><th>Ki</th><th>PM</th><th>overshoot</th><th>speed loop</th></tr>
</table>
<p class="note">Every number on this page comes from the simulation in <code>demo/engine.js</code>,
which is checked against the Python package by <code>tools/parity_check.py</code>.</p>
</div>

<script>
__ENGINE__
__COUPLING__
</script>
<script>
const PRESETS = __PRESETS__;
const state = { motor: "2207-drone", bw: 1000, delay: 2, load: 0.02, weFrac: 0.75 };
const $ = (id) => document.getElementById(id);

function params() {
  const p = PRESETS[state.motor];
  return { R: p.R_ohm, L: p.L_uh * 1e-6, ke: p.ke, J: p.J_kgm2, B: p.B_nms,
           polePairs: p.pole_pairs, vmax: p.vdc_v / Math.sqrt(3) };
}

function line(ctx, xs, ys, color, width) {
  ctx.beginPath();
  ctx.strokeStyle = color; ctx.lineWidth = width || 2; ctx.lineJoin = "round";
  for (let i = 0; i < xs.length; i++) {
    const x = i ? xs[i] : xs[0], y = ys[i];
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

function plot(canvas, series, opts) {
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  const pad = { l: 74, r: 22, t: 18, b: 46 };
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = "#11161d"; ctx.fillRect(0, 0, W, H);
  const xmin = opts.xmin, xmax = opts.xmax, ymin = opts.ymin, ymax = opts.ymax;
  const X = (v) => pad.l + (v - xmin) / (xmax - xmin) * (W - pad.l - pad.r);
  const Y = (v) => H - pad.b - (v - ymin) / (ymax - ymin) * (H - pad.t - pad.b);
  ctx.strokeStyle = "#232a33"; ctx.lineWidth = 1;
  ctx.font = "20px -apple-system,Segoe UI,Helvetica,Arial";
  ctx.fillStyle = "#7d8b99";
  for (let i = 0; i <= 5; i++) {
    const yv = ymin + (ymax - ymin) * i / 5;
    ctx.beginPath(); ctx.moveTo(pad.l, Y(yv)); ctx.lineTo(W - pad.r, Y(yv)); ctx.stroke();
    ctx.fillText(yv.toFixed(opts.ydec === undefined ? 1 : opts.ydec), 12, Y(yv) + 7);
  }
  for (let i = 0; i <= 5; i++) {
    const xv = xmin + (xmax - xmin) * i / 5;
    ctx.beginPath(); ctx.moveTo(X(xv), pad.t); ctx.lineTo(X(xv), H - pad.b); ctx.stroke();
    ctx.fillText(xv.toFixed(opts.xdec === undefined ? 1 : opts.xdec), X(xv) - 14, H - pad.b + 30);
  }
  if (opts.markerX !== undefined) {
    ctx.strokeStyle = "#3b4a58"; ctx.setLineDash([6, 6]);
    ctx.beginPath(); ctx.moveTo(X(opts.markerX), pad.t); ctx.lineTo(X(opts.markerX), H - pad.b); ctx.stroke();
    ctx.setLineDash([]);
  }
  series.forEach((s) => {
    const xs = s.points.map((p) => X(p[0]));
    const ys = s.points.map((p) => Y(p[1]));
    line(ctx, xs, ys, s.color, s.width);
  });
  ctx.fillStyle = "#8b98a5"; ctx.font = "20px -apple-system,Segoe UI,Helvetica,Arial";
  ctx.fillText(opts.xlabel, W - pad.r - 150, H - 10);
}

function render() {
  const p = params();
  const d = FOCSIM.designCurrent(p.R, p.L, state.bw);
  const m = FOCSIM.margins(p.R, p.L, d.Kp, d.Ki, state.delay / 20000);
  const cur = FOCSIM.simCurrent({ ...p, bandwidthHz: state.bw, delaySamples: state.delay,
                                  iRef: 5.0, tEnd: 0.004, fsw: 20000, wm: 0 });
  const cm = FOCSIM.stepMetrics(cur.trace, "i", 5.0);
  const spd = FOCSIM.simSpeed({ ...p, currentBandwidthHz: state.bw,
                                speedBandwidthHz: state.bw / 10, wRef: 100.0, tEnd: 0.30,
                                iMax: 10, loadTorqueStep: state.load, loadStepTime: 0.15,
                                delaySamples: state.delay, fsw: 20000 });
  const before = spd.trace.filter((q) => q.t <= 0.15);
  const sm = FOCSIM.stepMetrics(before, "w", 100.0);

  $("kp").textContent = d.Kp.toFixed(4);
  $("ki").textContent = d.Ki.toFixed(1);
  $("pm").textContent = m.phaseMarginDeg === null ? "unstable" : m.phaseMarginDeg.toFixed(0) + " deg";
  $("rise").textContent = cm.riseS === null ? "-" : (cm.riseS * 1e6).toFixed(0) + " us";

  const peakV = Math.max(...cur.trace.map((q) => Math.abs(q.v)));
  $("sat").innerHTML = peakV >= p.vmax - 1e-9
    ? '<span class="bad">voltage limit hit</span>: peak demand ' + peakV.toFixed(1) +
      ' V against a ' + p.vmax.toFixed(1) + ' V limit'
    : '<span class="good">inside the voltage limit</span>: peak demand ' + peakV.toFixed(1) +
      ' V of ' + p.vmax.toFixed(1) + ' V';

  plot($("c1"), [
    { color: "#3fb950", points: cur.trace.map((q) => [q.t * 1000, q.i]) },
    { color: "#2b3a46", width: 1, points: [[0, 5], [4, 5]] },
  ], { xmin: 0, xmax: 4, ymin: 0, ymax: Math.max(6, Math.max(...cur.trace.map((q) => q.i)) * 1.1),
       xlabel: "time (ms)" });
  $("c1n").textContent = "overshoot " + cm.overshootPct.toFixed(1) + " %, settles at " +
    cm.final.toFixed(3) + " A, peak voltage " + peakV.toFixed(1) + " V";

  plot($("c2"), [
    { color: "#3fb950", points: spd.trace.map((q) => [q.t * 1000, q.w]) },
    { color: "#2b3a46", width: 1, points: [[0, 100], [300, 100]] },
  ], { xmin: 0, xmax: 300, ymin: 0, ymax: 120, xdec: 0, ydec: 0, markerX: 150,
       xlabel: "time (ms)" });
  const dip = Math.min(...spd.trace.filter((q) => q.t > 0.15).map((q) => q.w));
  $("c2n").textContent = "speed overshoot " + sm.overshootPct.toFixed(1) +
    " %, dip after the load step " + ((100 - dip) / 100 * 100).toFixed(1) + " %";
}

function table() {
  const rows = Object.keys(PRESETS).map((name) => {
    const p = PRESETS[name];
    const R = p.R_ohm, L = p.L_uh * 1e-6, vmax = p.vdc_v / Math.sqrt(3);
    const bw = { "2207-drone": 1000, "5065-hub": 800, "servo-small": 500 }[name];
    const d = FOCSIM.designCurrent(R, L, bw);
    const m = FOCSIM.margins(R, L, d.Kp, d.Ki, 2 / 20000);
    const run = FOCSIM.simCurrent({ R, L, ke: p.ke, vmax, bandwidthHz: bw, delaySamples: 2,
                                    iRef: 5.0, tEnd: 0.004, fsw: 20000, wm: 0 });
    const cm = FOCSIM.stepMetrics(run.trace, "i", 5.0);
    return "<tr><td>" + name + "</td><td>" + (R * 1000).toFixed(0) + "</td><td>" + p.L_uh.toFixed(0) +
      "</td><td>" + p.ke.toFixed(4) + "</td><td>" + p.vdc_v.toFixed(0) + "</td><td>" + bw +
      " Hz</td><td>" + d.Kp.toFixed(4) + "</td><td>" + d.Ki.toFixed(1) + "</td><td>" +
      m.phaseMarginDeg.toFixed(0) + " deg</td><td>" + cm.overshootPct.toFixed(1) + " %</td><td>" +
      (bw / 10).toFixed(0) + " Hz</td></tr>";
  }).join("");
  $("tbl").innerHTML = $("tbl").innerHTML + rows;
}

function couplingCard() {
  // what the missing d axis does at this motor's own bus ceiling, from demo/coupling.js
  const motor = params();
  const ceiling = maxElectricalHz(motor, 5.0);
  const we = ceiling * state.weFrac;
  const free = simulateCoupling(motor, { bandwidthHz: state.bw, weHz: we });
  const fixed = simulateCoupling(motor, { bandwidthHz: state.bw, weHz: we, decoupled: true });
  const el = $("idx");
  const fmt = (v) => (Math.abs(v) < 0.05 ? 0.0 : v).toFixed(1);   // no "-0.0 A" in the card
  el.textContent = fmt(free.idFinal) + " to " + fmt(fixed.idFinal) + " A";
  el.title = "at " + we.toFixed(0) + " Hz electrical, " + state.motor +
             ": no d-axis control, then with the vd feedforward";
  $("wev").textContent = Math.round(100 * state.weFrac) + "% of " + ceiling.toFixed(0) + " Hz";
  const note = $("idxnote");
  const analytic = steadyStateDCurrent(motor, 5.0, 2 * Math.PI * we);
  note.textContent = "at " + we.toFixed(0) + " Hz electrical the plant settles at " +
    analytic.toFixed(1) + " A on the d axis with nothing holding it" +
    (free.voltageLimited ? ", and the inverter is saturating there." : ".");
}

function init() {
  const sel = $("motor");
  Object.keys(PRESETS).forEach((name) => {
    const o = document.createElement("option");
    o.value = name; o.textContent = name + " - " + PRESETS[name].label;
    sel.appendChild(o);
  });
  sel.value = state.motor;
  sel.onchange = () => { state.motor = sel.value; render(); couplingCard(); };
  $("bw").oninput = (e) => { state.bw = +e.target.value; $("bwv").textContent = state.bw + " Hz"; render(); couplingCard(); };
  $("delay").oninput = (e) => { state.delay = +e.target.value; $("delayv").textContent = state.delay; render(); };
  $("load").oninput = (e) => { state.load = +e.target.value; $("loadv").textContent = state.load.toFixed(3); render(); };
  $("we").oninput = (e) => { state.weFrac = (+e.target.value) / 100; couplingCard(); };
  table();
  render();
  couplingCard();
}
init();
</script>
</body></html>
"""


def main():
    engine = open(os.path.join(ROOT, "demo", "engine.js")).read()
    coupling_js = open(os.path.join(ROOT, "demo", "coupling.js")).read()
    html = (PAGE.replace("__CSS__", CSS)
                .replace("__ENGINE__", engine)
                .replace("__COUPLING__", coupling_js)
                .replace("__PRESETS__", json.dumps(PRESETS, indent=1)))
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "demo", "index.html")
    with open(out, "w") as fh:
        fh.write(html)
    print("wrote", out, len(html), "bytes")


if __name__ == "__main__":
    main()
