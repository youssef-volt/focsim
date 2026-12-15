// Run demo/coupling.js on a list of cases and print the results, for tools/parity_check.py.
const path = require("path");
const eng = require(path.join(__dirname, "..", "demo", "coupling.js"));
const cases = JSON.parse(process.argv[2]);
const out = cases.map((c) => {
  const motor = { R: c.R, L: c.L, ke: c.ke, vmax: c.vmax, polePairs: c.polePairs };
  const r = eng.simulateCoupling(motor, { bandwidthHz: c.bandwidthHz, iqRef: c.iqRef,
                                          weHz: c.weHz, tEnd: c.tEnd, decoupled: c.decoupled });
  return { idFinal: r.idFinal, iqFinal: r.iqFinal, iqError: r.iqError,
           peakVoltage: r.peakVoltage, voltageLimited: r.voltageLimited };
});
process.stdout.write(JSON.stringify(out));
