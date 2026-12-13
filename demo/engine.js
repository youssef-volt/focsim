/* focsim engine: the same discrete loop the Python package runs, in plain JS.
 *
 * Every function here mirrors focsim/sim.py and focsim/loops.py step for step:
 * the same control period, the same 40 plant sub-steps, the same two-control-period
 * transport delay, the same conditional-integration anti-windup, the same metrics.
 * tools/parity_check.py runs both and compares, so the page cannot drift from the CLI.
 */
(function (root) {
  "use strict";

  var SUBSTEPS = 40;

  function designCurrent(R, L, bandwidthHz) {
    var wc = 2 * Math.PI * bandwidthHz;
    return { Kp: L * wc, Ki: R * wc, wc: wc };
  }

  function designSpeed(J, B, kt, bandwidthHz) {
    var ws = 2 * Math.PI * bandwidthHz;
    return { Kp: (J * ws) / kt, Ki: (B * ws) / kt, ws: ws };
  }

  function loopGain(R, L, Kp, Ki, f, delayS) {
    // s = j*2*pi*f
    var w = 2 * Math.PI * f;
    // (Kp + Ki/(jw)) / (jwL + R)  * exp(-jw*delay)
    var numRe = Kp, numIm = -Ki / w;
    var denRe = R, denIm = w * L;
    var den = denRe * denRe + denIm * denIm;
    var re = (numRe * denRe + numIm * denIm) / den;
    var im = (numIm * denRe - numRe * denIm) / den;
    if (delayS) {
      var ph = -w * delayS;
      var c = Math.cos(ph), s = Math.sin(ph);
      var r2 = re * c - im * s;
      var i2 = re * s + im * c;
      re = r2; im = i2;
    }
    return { re: re, im: im };
  }

  function margins(R, L, Kp, Ki, delayS) {
    var fMin = 1, fMax = 200000, points = 4000;
    var prev = null, gainCross = null, shift = 0, last = null;
    for (var i = 0; i < points; i++) {
      var f = fMin * Math.pow(fMax / fMin, i / (points - 1));
      var g = loopGain(R, L, Kp, Ki, f, delayS || 0);
      var mag = Math.sqrt(g.re * g.re + g.im * g.im);
      var magDb = mag > 0 ? 20 * Math.log10(mag) : -400;
      var raw = (Math.atan2(g.im, g.re) * 180) / Math.PI;
      if (last !== null) {
        if (raw - last < -180) shift += 360;
        else if (raw - last > 180) shift -= 360;
      }
      last = raw;
      var phase = raw + shift;
      if (prev) {
        if (gainCross === null && prev.magDb > 0 && magDb <= 0) {
          var t = prev.magDb / (prev.magDb - magDb);
          var fg = prev.f * Math.pow(f / prev.f, t);
          var pg = prev.phase + (phase - prev.phase) * t;
          gainCross = { f: fg, pm: pg + 180 };
        }
      }
      prev = { f: f, magDb: magDb, phase: phase };
    }
    return gainCross ? { crossoverHz: gainCross.f, phaseMarginDeg: gainCross.pm }
                     : { crossoverHz: null, phaseMarginDeg: null };
  }

  function piStep(err, integ, Kp, Ki, Ts, vmax, antiWindup) {
    var trial = integ + Ki * Ts * err;
    var v = Kp * err + trial;
    if (v > vmax || v < -vmax) {
      v = v > 0 ? vmax : -vmax;
      if (antiWindup && (err > 0) === (v > 0)) trial = integ;
    }
    return { v: v, integ: trial };
  }

  function simCurrent(o) {
    var R = o.R, L = o.L, ke = o.ke, fsw = o.fsw || 20000, vmax = o.vmax,
        delay = o.delaySamples === undefined ? 2 : o.delaySamples,
        iRef = o.iRef, tEnd = o.tEnd || 0.004, wm = o.wm || 0,
        anti = o.antiWindup === undefined ? true : o.antiWindup;
    var d = designCurrent(R, L, o.bandwidthHz);
    var Ts = 1 / fsw, dt = Ts / SUBSTEPS;
    var i = 0, integ = 0, t = 0, bemf = ke * wm;
    var q = [];
    for (var k = 0; k < delay; k++) q.push(0);
    var trace = [];
    var n = Math.round(tEnd / Ts);
    for (var step = 0; step < n; step++) {
      var r = piStep(iRef - i, integ, d.Kp, d.Ki, Ts, vmax, anti);
      integ = r.integ;
      var v = r.v;
      if (q.length) { q.push(v); v = q.shift(); }
      for (var j = 0; j < SUBSTEPS; j++) {
        i += ((v - R * i - bemf) / L) * dt;
        t += dt;
      }
      trace.push({ t: t, i: i, v: v });
    }
    return { trace: trace, Kp: d.Kp, Ki: d.Ki };
  }

  function simSpeed(o) {
    var R = o.R, L = o.L, ke = o.ke, kt = ke, J = o.J, B = o.B,
        fsw = o.fsw || 20000, vmax = o.vmax,
        delay = o.delaySamples === undefined ? 2 : o.delaySamples,
        wRef = o.wRef, tEnd = o.tEnd || 0.30, iMax = o.iMax || 10,
        loadStep = o.loadTorqueStep || 0, loadTime = o.loadStepTime === undefined ? 0.15 : o.loadStepTime;
    var ci = designCurrent(R, L, o.currentBandwidthHz);
    var si = designSpeed(J, B, kt, o.speedBandwidthHz);
    var Ts = 1 / fsw, dt = Ts / SUBSTEPS;
    var w = 0, i = 0, iInteg = 0, wInteg = 0, t = 0, load = 0;
    var q = [];
    for (var k = 0; k < delay; k++) q.push(0);
    var trace = [];
    var slow = 10, iqRef = 0;
    var n = Math.round(tEnd / Ts);
    for (var step = 0; step < n; step++) {
      if (step % slow === 0) {
        var ew = wRef - w;
        wInteg += si.Ki * (Ts * slow) * ew;
        iqRef = si.Kp * ew + wInteg;
        if (iqRef > iMax) { iqRef = iMax; if (ew > 0) wInteg -= si.Ki * (Ts * slow) * ew; }
        else if (iqRef < -iMax) { iqRef = -iMax; if (ew < 0) wInteg -= si.Ki * (Ts * slow) * ew; }
      }
      if (t >= loadTime) load = loadStep;
      var r = piStep(iqRef - i, iInteg, ci.Kp, ci.Ki, Ts, vmax, true);
      iInteg = r.integ;
      var v = r.v;
      if (q.length) { q.push(v); v = q.shift(); }
      for (var j = 0; j < SUBSTEPS; j++) {
        i += ((v - R * i - ke * w) / L) * dt;
        w += ((kt * i - B * w - load) / J) * dt;
        t += dt;
      }
      trace.push({ t: t, w: w, i: i });
    }
    return { trace: trace };
  }

  function stepMetrics(trace, key, target, band) {
    band = band || 0.02;
    if (!trace.length) return {};
    var start = trace[0][key], span = target - start, final = trace[trace.length - 1][key];
    var t10 = null, t90 = null;
    for (var k = 0; k < trace.length; k++) {
      if (t10 === null && trace[k][key] - start >= 0.1 * span) t10 = trace[k].t;
      if (t90 === null && trace[k][key] - start >= 0.9 * span) { t90 = trace[k].t; break; }
    }
    var peak = -Infinity;
    for (var m = 0; m < trace.length; m++) peak = Math.max(peak, trace[m][key]);
    var over = span > 0 ? ((peak - target) / Math.abs(span)) * 100 : 0;
    var tol = Math.abs(span) * band, settle = null;
    for (var n = trace.length - 1; n >= 0; n--) {
      if (Math.abs(trace[n][key] - target) > tol) { settle = trace[Math.min(n + 1, trace.length - 1)].t; break; }
    }
    return {
      riseS: t10 !== null && t90 !== null ? t90 - t10 : null,
      overshootPct: Math.max(0, over),
      settlingS: settle,
      final: final,
      error: final - target
    };
  }

  var api = { designCurrent: designCurrent, designSpeed: designSpeed, margins: margins,
              simCurrent: simCurrent, simSpeed: simSpeed, stepMetrics: stepMetrics };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.FOCSIM = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
