// Runs the demo engine under node for tools/parity_check.py.
const path = require("path");
const engine = require(path.join(__dirname, "..", "demo", "engine.js"));

const cases = JSON.parse(process.argv[2]);
const out = cases.map((c) => {
  const run = engine.simCurrent({
    R: c.R, L: c.L, ke: c.ke, vmax: c.vmax, bandwidthHz: c.bandwidthHz,
    delaySamples: c.delaySamples, iRef: 5.0, tEnd: 0.004, fsw: 20000, wm: 0,
  });
  const sm = engine.stepMetrics(run.trace, "i", 5.0);
  const srun = engine.simSpeed({
    R: c.R, L: c.L, ke: c.ke, J: c.J, B: c.B, vmax: c.vmax,
    currentBandwidthHz: c.bandwidthHz, speedBandwidthHz: c.bandwidthHz / 10,
    wRef: 100.0, tEnd: 0.30, iMax: 10, loadTorqueStep: 0.02, loadStepTime: 0.15,
    delaySamples: c.delaySamples, fsw: 20000,
  });
  const before = srun.trace.filter((p) => p.t <= 0.15);
  const ss = engine.stepMetrics(before, "w", 100.0);
  return {
    riseS: sm.riseS, overshootPct: sm.overshootPct, finalI: sm.final,
    speedRiseS: ss.riseS, speedFinal: ss.final, speedOvershootPct: ss.overshootPct,
  };
});
process.stdout.write(JSON.stringify(out));
