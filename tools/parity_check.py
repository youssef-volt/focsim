"""Check that the browser engine and the Python package agree.

The demo page runs its own copy of the loop in JavaScript so it works with no server.
This script runs the same parameter sets through both and prints the differences, so
the page cannot quietly drift away from the CLI.

    python3 tools/parity_check.py
"""
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from focsim import coupling, metrics, motor as motor_mod, sim  # noqa: E402

CASES = [
    {"motor": "2207-drone", "bandwidthHz": 1000.0, "delaySamples": 2},
    {"motor": "2207-drone", "bandwidthHz": 500.0, "delaySamples": 2},
    {"motor": "5065-hub", "bandwidthHz": 800.0, "delaySamples": 2},
    {"motor": "servo-small", "bandwidthHz": 500.0, "delaySamples": 0},
    {"motor": "servo-small", "bandwidthHz": 1200.0, "delaySamples": 1},
]


def python_case(c):
    m = motor_mod.get(c["motor"])
    run = sim.sim_current_step(m, c["bandwidthHz"], i_ref=5.0, t_end=0.004,
                               delay_samples=c["delaySamples"])
    sm = metrics.step_metrics(run["trace"], "i", 5.0)
    srun = sim.sim_speed_step(m, c["bandwidthHz"], c["bandwidthHz"] / 10.0, w_ref=100.0,
                              t_end=0.30, i_max=10.0, load_torque_step=0.02,
                              load_step_time=0.15, delay_samples=c["delaySamples"])
    ss = metrics.step_metrics([p for p in srun["trace"] if p["t"] <= 0.15], "w", 100.0)
    return {
        "riseS": sm["rise_s"], "overshootPct": sm["overshoot_pct"],
        "finalI": sm["final"], "speedRiseS": ss["rise_s"],
        "speedFinal": ss["final"], "speedOvershootPct": ss["overshoot_pct"],
    }


def js_cases(cases):
    payload = []
    for c in cases:
        m = motor_mod.get(c["motor"])
        payload.append(dict(c, R=m["R"], L=m["L"], ke=m["ke"], J=m["J"], B=m["B"],
                            vmax=m["vmax"]))
    script = os.path.join(ROOT, "tools", "parity_node.js")
    out = subprocess.check_output(["node", script, json.dumps(payload)], text=True)
    return json.loads(out)


COUPLING_CASES = [
    {"motor": "2207-drone", "weFrac": 0.0, "decoupled": False},
    {"motor": "2207-drone", "weFrac": 0.5, "decoupled": False},
    {"motor": "2207-drone", "weFrac": 0.9, "decoupled": True},
    {"motor": "5065-hub", "weFrac": 0.25, "decoupled": False},
    {"motor": "5065-hub", "weFrac": 0.75, "decoupled": False},
    {"motor": "5065-hub", "weFrac": 0.75, "decoupled": True},
]


def python_coupling(c):
    m = motor_mod.get(c["motor"])
    ceiling = coupling.max_electrical_hz(m, 5.0)
    we = ceiling * c["weFrac"]
    r = coupling.simulate(m, 1000.0, iq_ref=5.0, we_hz=we, t_end=0.025,
                          decoupled=c["decoupled"])
    return {"idFinal": r["id_final"], "iqFinal": r["iq_final"], "iqError": r["iq_error"],
            "peakVoltage": r["peak_voltage_v"], "voltageLimited": r["voltage_limited"],
            "weHz": we, "ceiling": ceiling}


def js_coupling(cases):
    payload = []
    for c in cases:
        m = motor_mod.get(c["motor"])
        ceiling = coupling.max_electrical_hz(m, 5.0)
        payload.append({"R": m["R"], "L": m["L"], "ke": m["ke"], "vmax": m["vmax"],
                        "polePairs": m.get("pole_pairs", 7),
                        "bandwidthHz": 1000.0, "iqRef": 5.0, "tEnd": 0.025,
                        "weHz": ceiling * c["weFrac"], "decoupled": c["decoupled"]})
    script = os.path.join(ROOT, "tools", "parity_coupling.js")
    out = subprocess.check_output(["node", script, json.dumps(payload)], text=True)
    return json.loads(out)


def coupling_section():
    py = [python_coupling(c) for c in COUPLING_CASES]
    js = js_coupling(COUPLING_CASES)
    worst = 0.0
    print("")
    print("coupled dq model: python against demo/coupling.js")
    print("%-13s %8s %6s | %-18s | %-18s" % ("motor", "we Hz", "dec", "python id/iq", "js id/iq"))
    for c, p, j in zip(COUPLING_CASES, py, js):
        scale = max(abs(p["idFinal"]), abs(p["iqFinal"]), 1e-6)
        diff = max(abs(p["idFinal"] - j["idFinal"]), abs(p["iqFinal"] - j["iqFinal"])) / scale
        worst = max(worst, diff)
        print("%-13s %8.1f %6s | %8.3f %8.3f | %8.3f %8.3f  rel %.2e" % (
            c["motor"], p["weHz"], "yes" if c["decoupled"] else "no",
            p["idFinal"], p["iqFinal"], j["idFinal"], j["iqFinal"], diff))
    return worst


def main():
    py = [python_case(c) for c in CASES]
    js = js_cases(CASES)
    worst = 0.0
    print("%-13s %6s %5s | %-22s | %-22s" % ("motor", "bw", "dly", "python rise/over", "js rise/over"))
    for c, p, j in zip(CASES, py, js):
        for key in ("riseS", "speedRiseS"):
            a, b = p[key], j[key]
            if a is None and b is None:
                continue
            rel = abs((a or 0) - (b or 0)) / max(abs(a or 1e-9), 1e-12)
            worst = max(worst, rel)
        for key in ("overshootPct", "speedOvershootPct"):
            worst = max(worst, abs(p[key] - j[key]) / 100.0)
        for key in ("finalI", "speedFinal"):
            worst = max(worst, abs(p[key] - j[key]) / max(abs(p[key]), 1e-9))
        print("%-13s %6.0f %5d | %8.1f us %6.1f %%   | %8.1f us %6.1f %%" % (
            c["motor"], c["bandwidthHz"], c["delaySamples"],
            (p["riseS"] or 0) * 1e6, p["overshootPct"],
            (j["riseS"] or 0) * 1e6, j["overshootPct"]))
    print("\nworst relative difference: %.3e" % worst)
    worst_coupling = coupling_section()
    ok = worst < 2e-3 and worst_coupling < 2e-3
    print("parity:", "OK" if ok else "MISMATCH")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
