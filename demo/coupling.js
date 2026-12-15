// Both axes, with the cross terms, in plain JavaScript.
//
// The same model as focsim/coupling.py: the q-axis PI the rest of the tool designs, no d-axis
// controller unless decoupled is set, and the plant
//
//     L did/dt = vd - R id + we L iq
//     L diq/dt = vq - R iq - we L id - (ke / p) we
//
// ke is V per *mechanical* rad/s, as motor.py documents, so the back-EMF at an electrical
// frequency is ke * (we / p) with p the pole-pair count. Getting that wrong is a factor of p.
//
// tools/parity_check.py runs this file under node against the Python version, so the page and
// the package cannot drift apart.

function simulateCoupling(motor, opts) {
  const o = opts || {};
  const bandwidth = o.bandwidthHz || 1000.0;
  const iqRef = o.iqRef === undefined ? 5.0 : o.iqRef;
  const weHz = o.weHz || 0.0;
  const tEnd = o.tEnd || 0.025;
  const fsw = o.fsw || 20000.0;
  const substeps = o.substeps || 40;
  const decoupled = !!o.decoupled;
  const bemfFeedforward = o.bemfFeedforward === undefined ? true : !!o.bemfFeedforward;
  const vmax = o.vmax === undefined ? motor.vmax : o.vmax;

  const Ts = 1.0 / fsw;
  const dt = Ts / substeps;
  const we = 2 * Math.PI * weHz;
  const wm = we / (motor.polePairs || 7);      // ke is per mechanical rad/s
  const wc = 2 * Math.PI * bandwidth;
  const Kp = motor.L * wc;
  const Ki = motor.R * wc;
  const L = motor.L;
  const R = motor.R;

  let id = 0.0, iq = 0.0, integD = 0.0, integQ = 0.0;
  let vdCmd = 0.0, vqCmd = 0.0;
  let peakV = 0.0;
  const n = Math.round(tEnd / dt);
  for (let k = 0; k < n; k++) {
    if (k % substeps === 0) {
      if (decoupled) {
        const errD = 0.0 - id;
        const trialD = integD + Ki * Ts * errD;
        let vd = Kp * errD + trialD - we * L * iq;
        integD = Math.abs(vd) <= vmax ? trialD : integD;
        vdCmd = Math.max(-vmax, Math.min(vmax, vd));
      } else {
        vdCmd = 0.0;
      }
      const errQ = iqRef - iq;
      const trialQ = integQ + Ki * Ts * errQ;
      let vq = Kp * errQ + trialQ + (bemfFeedforward ? motor.ke * wm : 0.0);
      if (Math.abs(vq) <= vmax) integQ = trialQ;
      vqCmd = Math.max(-vmax, Math.min(vmax, vq));
      peakV = Math.max(peakV, Math.abs(vdCmd), Math.abs(vqCmd));
    }
    const did = (vdCmd - R * id + we * L * iq) / L;
    const diq = (vqCmd - R * iq - we * L * id - motor.ke * wm) / L;
    id += did * dt;
    iq += diq * dt;
  }
  return { idFinal: id, iqFinal: iq, iqError: iqRef - iq,
           peakVoltage: peakV, voltageLimited: peakV >= vmax - 1e-9 };
}

function steadyStateDCurrent(motor, iq, weRadS) {
  return weRadS * motor.L * iq / motor.R;
}

function maxElectricalHz(motor, iqRef, vmax) {
  const v = vmax === undefined ? motor.vmax : vmax;
  const p = motor.polePairs || 7;
  return (v - motor.R * iqRef) / (motor.ke / p + motor.L * iqRef) / (2 * Math.PI);
}

if (typeof module !== "undefined") {
  module.exports = { simulateCoupling, steadyStateDCurrent, maxElectricalHz };
}
