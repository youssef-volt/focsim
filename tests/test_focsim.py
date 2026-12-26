"""Tests that run without pytest: python3 tests/test_focsim.py"""
import json
import math
import pathlib
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from focsim import adapt, autotune, cascade, coupling, encoder, fieldweakening as fw, loops, metrics, motor as motor_mod, sensing, sim, switching, thermal_estimate, winding

fails = []


ran = [0]


def check(name, cond, detail=""):
    ran[0] += 1
    if not cond:
        fails.append("%s %s" % (name, detail))
        print("FAIL", name, detail)
    else:
        print("ok  ", name)


m = motor_mod.get("2207-drone")

# 1. the textbook design really lands on the requested bandwidth
for bw in (200.0, 1000.0, 2000.0):
    ci = loops.current_pi(m, bw)
    tf = lambda s, ci=ci: loops.current_loop(m, ci["Kp"], ci["Ki"], s)
    got = loops.closed_loop_bandwidth(tf)
    check("bandwidth %g Hz" % bw, abs(got - bw) / bw < 0.05, "got %.1f" % got)

# 2. zero cancellation leaves a 90 degree phase margin, so the loop is never marginal
ci = loops.current_pi(m, 1000.0)
delay = 2.0 / 20000.0
tf = lambda s: loops.current_loop(m, ci["Kp"], ci["Ki"], s)
tf_d = lambda s: loops.current_loop(m, ci["Kp"], ci["Ki"], s, delay_s=delay)
mi = loops.margins(tf)
mi_d = loops.margins(tf_d)
check("phase margin near 90", abs(mi["phase_margin_deg"] - 90.0) < 2.0, str(mi["phase_margin_deg"]))
# a first-order plant with a PI has -90 degrees of phase asymptotically, so the
# classic gain margin is infinite; the phase margin is the whole story here
check("gain margin absent as expected", mi["gain_margin_db"] is None, str(mi["gain_margin_db"]))
check("delay costs phase margin", 40.0 < mi_d["phase_margin_deg"] < mi["phase_margin_deg"],
      "%.1f vs %.1f" % (mi_d["phase_margin_deg"], mi["phase_margin_deg"]))

# 3. the simulated step reaches the reference and stays there
run = sim.sim_current_step(m, 1000.0, i_ref=5.0, t_end=0.004)
sm = metrics.step_metrics(run["trace"], "i", 5.0)
check("current step settles", abs(sm["error"]) < 0.02 * 5.0, "err %.3f" % sm["error"])
check("rise time in a plausible range", 0.00005 < sm["rise_s"] < 0.002, "%.6f" % sm["rise_s"])
# with two control periods of delay the 1 kHz design overshoots well above the
# ideal first-order response; that is the point of the tool, so pin the range
check("delay makes the step overshoot", 5.0 < sm["overshoot_pct"] < 45.0, "%.2f" % sm["overshoot_pct"])

# 4. voltage limit is respected
vmax = m["vmax"]
check("voltage limit respected", all(abs(p["v"]) <= vmax + 1e-9 for p in run["trace"]),
      str(max(abs(p["v"]) for p in run["trace"])))

# 5. windup is visible: without anti-windup the overshoot is larger
hard = sim.sim_current_step(m, 2000.0, i_ref=20.0, t_end=0.006, anti_windup=True)
windy = sim.sim_current_step(m, 2000.0, i_ref=20.0, t_end=0.006, anti_windup=False)
o_anti = metrics.step_metrics(hard["trace"], "i", 20.0)["overshoot_pct"]
o_wind = metrics.step_metrics(windy["trace"], "i", 20.0)["overshoot_pct"]
check("anti-windup cuts overshoot", o_anti < o_wind, "%.1f vs %.1f" % (o_anti, o_wind))

# 6. speed loop tracks a step and rejects a load step
srun = sim.sim_speed_step(m, 1000.0, 100.0, w_ref=100.0, t_end=0.30, i_max=10.0,
                          load_torque_step=0.02, load_step_time=0.15)
before = [p for p in srun["trace"] if p["t"] <= 0.15]
ss = metrics.step_metrics(before, "w", 100.0)
check("speed step reaches reference", abs(ss["error"]) < 2.0, "err %.2f rad/s" % ss["error"])
dip = metrics.disturbance_dip(srun["trace"], "w", 100.0, 0.15)
check("load step is rejected", dip["recovery_s"] is not None and dip["recovery_s"] < 0.2,
      str(dip["recovery_s"]))

# 7. a hopeless design is reported, not hidden: high bandwidth against a slow plant
slow = motor_mod.get("servo-small")
ci_fast = loops.current_pi(slow, 20000.0)
tf_fast = lambda s: loops.current_loop(slow, ci_fast["Kp"], ci_fast["Ki"], s)
check("absurd bandwidth still returns a number", loops.closed_loop_bandwidth(tf_fast) is not None)

# 8. the overshoot cliff: a higher bandwidth must not be quieter than a lower one
lo = sim.sim_current_step(m, 500.0, i_ref=5.0, t_end=0.004, delay_samples=2)
hi = sim.sim_current_step(m, 2000.0, i_ref=5.0, t_end=0.004, delay_samples=2)
o_lo = metrics.step_metrics(lo["trace"], "i", 5.0)["overshoot_pct"]
o_hi = metrics.step_metrics(hi["trace"], "i", 5.0)["overshoot_pct"]
check("higher bandwidth rings more", o_hi > o_lo + 20.0, "%.1f vs %.1f" % (o_hi, o_lo))

# 9. tune builds the same motor the example set does, so the CLI path is not a second model
from focsim.__main__ import motor_from_args, max_bandwidth_with_overshoot


class Args(object):
    resistance_mohm = 120.0
    inductance_uh = 45.0
    ke = 0.00584
    inertia = 5.0e-6
    friction = 1.0e-6
    vdc = 16.8
    pole_pairs = 7
    label = "same as 2207-drone"


custom = motor_from_args(Args())
for key in ("R", "L", "kt", "J", "B", "vmax"):
    check("tune motor %s matches the example" % key,
          abs(custom[key] - m[key]) <= 1e-12 * max(abs(m[key]), 1e-12),
          "%r vs %r" % (custom[key], m[key]))

# 10. a smaller bus cannot buy a higher bandwidth
low_bus = dict(custom, vdc_v=8.5, vmax=8.5 / 3 ** 0.5)
check("a smaller bus cannot buy a higher bandwidth",
      (max_bandwidth_with_overshoot(low_bus)["bandwidth_hz"] or 0.0)
      <= (max_bandwidth_with_overshoot(custom)["bandwidth_hz"] or 0.0))

# 11. the coupled simulation settles where the plant equations say it should
hub = motor_mod.get("5065-hub")
ceiling = coupling.max_electrical_hz(hub, 5.0)
for frac in (0.25, 0.5, 0.75):
    f = ceiling * frac
    r = coupling.simulate(hub, 1000.0, iq_ref=5.0, we_hz=f, t_end=0.025)
    # against the current the loop actually reached, not the reference: near the bus
    # ceiling the q axis falls a little short and the d-axis steady state follows it down
    want = coupling.steady_state_d_current(hub, r["iq_final"], 2 * math.pi * f)
    check("d-axis current follows we*L*iq/R at %.0f Hz" % f,
          abs(r["id_final"] - want) <= 0.02 * abs(want) + 0.02,
          "%.2f vs %.2f" % (r["id_final"], want))

# 12. decoupling actually holds the d axis
r = coupling.simulate(hub, 1000.0, iq_ref=5.0, we_hz=ceiling * 0.5, t_end=0.025, decoupled=True)
check("decoupling holds id near zero", abs(r["id_final"]) < 0.1, r["id_final"])

# 13. with no speed there is no coupling at all
r = coupling.simulate(hub, 1000.0, iq_ref=5.0, we_hz=0.0, t_end=0.025)
check("no speed, no d-axis current", abs(r["id_final"]) < 1e-9, r["id_final"])

# 14. the bus ceiling falls as the current reference rises
check("a bigger current reference lowers the ceiling",
      coupling.max_electrical_hz(hub, 10.0) < coupling.max_electrical_hz(hub, 2.0))

# 15. a clean measurement has no ripple
rep_clean = sensing.report(motor_mod.get("2207-drone"), "2207-drone", bandwidth_hz=700.0, noise_a=0.0)
check("no noise, no ripple", rep_clean["rows"][0]["ripple_a"] < 1e-3,
      rep_clean["rows"][0]["ripple_a"])

# 16. more noise, more ripple
r_low = sensing.one(motor_mod.get("2207-drone"), 700.0, None, noise_a=0.1)
r_high = sensing.one(motor_mod.get("2207-drone"), 700.0, None, noise_a=0.6)
check("ripple grows with the noise", r_high["ripple_a"] > 3 * r_low["ripple_a"],
      "%.3f vs %.3f A" % (r_high["ripple_a"], r_low["ripple_a"]))

# 17. the filter buys ripple and pays phase margin
rep = sensing.report(motor_mod.get("2207-drone"), "2207-drone", bandwidth_hz=700.0)
none_row, slow_row = rep["rows"][0], rep["rows"][-1]
check("filtering cuts the ripple", slow_row["ripple_a"] < 0.7 * none_row["ripple_a"],
      "%.3f vs %.3f A" % (slow_row["ripple_a"], none_row["ripple_a"]))
check("filtering costs phase margin",
      slow_row["phase_margin_deg"] < none_row["phase_margin_deg"] - 20.0,
      "%.1f vs %.1f deg" % (slow_row["phase_margin_deg"], none_row["phase_margin_deg"]))

# 18. the margin falls monotonically as the filter slows down
pms = [r["phase_margin_deg"] for r in rep["rows"]]
check("margin falls as the filter corner falls", all(b <= a + 1e-9 for a, b in zip(pms, pms[1:])),
      " ".join("%.0f" % p for p in pms))

# 18b. a zero measurement delay is the model exactly as it was
fb0 = sim.sim_current_step(motor_mod.get("2207-drone"), 700.0)
fb0b = sim.sim_current_step(motor_mod.get("2207-drone"), 700.0, feedback_delay_samples=0)
check("no measurement delay leaves the trace identical", fb0["trace"] == fb0b["trace"])

# 18c. a late measurement costs margin and overshoot, and the analytic column predicts the total delay
fb_rows = sensing.feedback_delay_table(motor_mod.get("2207-drone"), 700.0)
check("one late period costs about twelve degrees",
      11.0 < fb_rows[0]["phase_margin_deg"] - fb_rows[1]["phase_margin_deg"] < 14.0,
      "%.1f deg" % (fb_rows[0]["phase_margin_deg"] - fb_rows[1]["phase_margin_deg"]))
check("one late period more than triples the overshoot",
      fb_rows[1]["overshoot_pct"] > 3.0 * fb_rows[0]["overshoot_pct"],
      "%.1f%% vs %.1f%%" % (fb_rows[1]["overshoot_pct"], fb_rows[0]["overshoot_pct"]))
check("overshoot grows with every added period",
      all(b["overshoot_pct"] > a["overshoot_pct"] for a, b in zip(fb_rows, fb_rows[1:])),
      " ".join("%.0f%%" % r["overshoot_pct"] for r in fb_rows))
_pi = loops.current_pi(motor_mod.get("2207-drone"), 700.0)
_mg = loops.margins(lambda s: loops.current_loop(motor_mod.get("2207-drone"), _pi["Kp"], _pi["Ki"],
                                                 s, delay_s=4 * 50e-6))
check("the reported margin is the loop margin at the total delay",
      abs(fb_rows[2]["phase_margin_deg"] - _mg["phase_margin_deg"]) < 1e-9,
      "%.6f vs %.6f" % (fb_rows[2]["phase_margin_deg"], _mg["phase_margin_deg"]))
md = sensing.feedback_delay_markdown(fb_rows, "2207-drone", 700.0)
check("the late-measurement table renders, and says when a row never settles",
      "measurement delay" in md and "not within 12 ms" in md, md.splitlines()[-1])

# 19. the closed-form base speed agrees with a numeric scan of the voltage
hub_motor = motor_mod.get("5065-hub")
we_exact = fw.max_we_without_field_weakening(hub_motor, 5.0)
scan = None
for k in range(4001):
    we = we_exact * 0.9 * (1.3 ** (k / 4000.0))
    if fw.voltage(hub_motor, 0.0, 5.0, we)["fits"]:
        scan = we
check("base speed matches a numeric scan", scan is not None and abs(scan / we_exact - 1) < 0.01,
      "%.1f vs %.1f rad/s" % (scan or 0, we_exact))

# 20. field weakening never costs speed, and the id it uses is inside the current circle
for name in ("5065-hub", "2207-drone", "servo-small"):
    mo = motor_mod.get(name)
    base = fw.max_we_without_field_weakening(mo, 5.0)
    top = fw.max_we_with_field_weakening(mo, 5.0, 10.0)
    check("%s: field weakening extends the speed" % name, top >= base - 1e-9,
          "%.1f -> %.1f Hz" % (base / 6.283185, top / 6.283185))
    id_top = fw.best_id(mo, 5.0, top, 10.0)
    check("%s: id stays inside the current circle" % name,
          -1e-9 <= -id_top <= (10.0 ** 2 - 25.0) ** 0.5 + 1e-9,
          "%+.3f A" % id_top)

# 21. more current headroom buys more speed
small = fw.report(motor_mod.get("5065-hub"), "hub", iq_a=5.0, imax_a=6.0)
big = fw.report(motor_mod.get("5065-hub"), "hub", iq_a=5.0, imax_a=20.0)
check("more headroom, more field weakening", big["top_hz"] > small["top_hz"],
      "%.0f vs %.0f Hz" % (big["top_hz"], small["top_hz"]))

# 22. the conservative linear estimate is below the exact root, which is what the coupling sweep used
for name in ("5065-hub", "2207-drone"):
    mo = motor_mod.get(name)
    exact = fw.max_we_without_field_weakening(mo, 5.0)
    linear = fw.linear_estimate_we(mo, 5.0)
    check("%s: the linear estimate is the conservative one" % name, linear < exact,
          "%.1f vs %.1f rad/s" % (linear, exact))

# 23. a clean recording gives back the resistance and the inductance it was made with
rec = autotune.record_step(m, noise_a=0.0, quant_a=autotune.QUANT_A, seed=0)
fit = autotune.fit_step(rec, delay_samples=2.0)
check("autotune: R from a clean step", abs(fit["R_ohm"] - m["R"]) / m["R"] < 0.002,
      "%.5f vs %.5f ohm" % (fit["R_ohm"], m["R"]))
check("autotune: L from a clean step", abs(fit["L_h"] - m["L"]) / m["L"] < 0.01,
      "%.1f vs %.1f uH" % (fit["L_uh"], m["L"] * 1e6))

# 24. the recording carries the applied delay, so a fit that searches for it loses precision:
# the delay and the time constant trade against each other, and noise exploits the freedom
free_err, fixed_err = [], []
for seed in range(6):
    rec = autotune.record_step(m, noise_a=0.1, quant_a=autotune.QUANT_A, seed=seed)
    a = autotune.fit_step(rec)
    b = autotune.fit_step(rec, delay_samples=2.0)
    free_err.append(abs(a["L_h"] - m["L"]))
    fixed_err.append(abs(b["L_h"] - m["L"]))
free_med = sorted(free_err)[len(free_err) // 2]
fixed_med = sorted(fixed_err)[len(fixed_err) // 2]
check("autotune: fixing the delay beats searching for it", fixed_med < free_med,
      "%.2f vs %.2f uH median error" % (fixed_med * 1e6, free_med * 1e6))

# 25. a loop designed from the fitted parameters behaves like one designed from the true ones
rec = autotune.record_step(m, noise_a=autotune.NOISE_A, quant_a=autotune.QUANT_A, seed=3)
fit = autotune.fit_step(rec, delay_samples=2.0)
cost = autotune.closed_loop_cost(fit, m, 800.0)
check("autotune: the fitted design lands on the true plant",
      abs(cost["overshoot_pp"]) < 1.5,
      "overshoot %.2f -> %.2f%%" % (cost["true"]["overshoot_pct"], cost["fitted"]["overshoot_pct"]))

# 26. the method trusts the commanded voltage, so a bus that is 5% high reads as 5% low resistance
nominal = min(m["vmax"], m["R"] * autotune.I_STEP_A)
rec = autotune.record_step(m, v_step_v=nominal * 1.05, noise_a=0.0, quant_a=0.0, seed=0)
rec["v_step_v"] = nominal          # the fitter only knows what was commanded, not what was applied
bias = autotune.fit_step(rec, delay_samples=2.0)
err_pct = (bias["R_ohm"] - m["R"]) / m["R"] * 100.0
check("autotune: a 5% voltage error shows as -4.8% in R", -5.6 < err_pct < -4.0,
      "%.2f%%" % err_pct)

# 27. back-calculation trades overshoot for settling time against conditional integration
m20 = motor_mod.get("2207-drone")
pi20 = loops.current_pi(m20, 1000.0)
tt = pi20["Kp"] / pi20["Ki"]
runs = {}
for key, aw, tracking in (("none", False, None), ("cond", True, None),
                          ("back", "backcalc", tt)):
    run = sim.sim_current_step(m20, 1000.0, i_ref=20.0, t_end=0.004, vmax=4.9,
                               anti_windup=aw, tracking_s=tracking)
    sm = metrics.step_metrics(run["trace"], "i", 20.0)
    runs[key] = {"over": sm["overshoot_pct"], "settle": sm["settling_s"],
                 "peak": max(p["i"] for p in run["trace"]),
                 "u_max": max(p["u"] for p in run["trace"])}
check("backcalc settles faster than conditional",
      runs["back"]["settle"] < runs["cond"]["settle"],
      "%.2f vs %.2f ms" % (runs["back"]["settle"] * 1000, runs["cond"]["settle"] * 1000))
check("backcalc overshoots more than conditional",
      runs["back"]["over"] > runs["cond"]["over"],
      "%.1f vs %.1f %%" % (runs["back"]["over"], runs["cond"]["over"]))
check("no anti-windup is the worst of the three",
      runs["none"]["over"] > runs["back"]["over"] and runs["none"]["peak"] > runs["back"]["peak"],
      "%.1f%% peak %.2f A" % (runs["none"]["over"], runs["none"]["peak"]))
check("the integrator winds up furthest with no anti-windup",
      runs["none"]["u_max"] > runs["back"]["u_max"] > runs["cond"]["u_max"],
      "%.2f / %.2f / %.2f A" % (runs["none"]["u_max"], runs["back"]["u_max"], runs["cond"]["u_max"]))

# 28. the tracking time constant walks the trade: short is conditional, long is nothing at all
overs = []
for mult in (0.1, 1.0, 4.0):
    run = sim.sim_current_step(m20, 1000.0, i_ref=20.0, t_end=0.004, vmax=4.9,
                               anti_windup="backcalc", tracking_s=mult * tt)
    overs.append(metrics.step_metrics(run["trace"], "i", 20.0)["overshoot_pct"])
check("a longer tracking time constant overshoots more",
      overs[0] < overs[1] < overs[2], ["%.1f%%" % o for o in overs])
check("very short tracking looks like conditional integration", overs[0] < 0.5,
      "%.1f%%" % overs[0])

# 29a. clamping the current lowers the peak and holds the current at the limit
m20b = motor_mod.get("2207-drone")
free_run = sim.sim_current_step(m20b, 1000.0, i_ref=20.0, t_end=0.004, vmax=4.9,
                                anti_windup="backcalc")
clamped = sim.sim_current_step(m20b, 1000.0, i_ref=20.0, t_end=0.004, vmax=4.9,
                               anti_windup="backcalc", current_limit_a=10.0)
peak_free = max(p["i"] for p in free_run["trace"])
peak_clamped = max(p["i"] for p in clamped["trace"])
check("clamping the current lowers the peak", peak_clamped < peak_free,
      "%.2f vs %.2f A" % (peak_clamped, peak_free))
check("the clamped run settles on the limit", abs(clamped["trace"][-1]["i"] - 10.0) < 0.05,
      "%.3f A" % clamped["trace"][-1]["i"])

# 29b. and it cannot beat the physical bound: the winding integrates vmax*Td/L during the delay
bound = sim.unavoidable_overshoot_a(m20b, vmax=4.9, delay_samples=2, fsw=20000.0)
check("the bound is vmax*Td/L", abs(bound - 4.9 * (2 / 20000.0) / m20b["L"]) < 1e-9, "%.2f A" % bound)
check("the clamped peak stays inside limit + bound", peak_clamped <= 10.0 + bound + 0.05,
      "%.2f vs %.2f A" % (peak_clamped, 10.0 + bound))
check("the clamped peak is not far below the bound either", peak_clamped > 10.0 + 0.5 * bound,
      "%.2f A" % peak_clamped)

# 29. the trace carries the integrator, so the figure can show what it does
check("the current trace records the integrator",
      all("u" in p for p in run["trace"]) and len(run["trace"]) > 10)

# 30. the cascade ratio: margin falls as the loops approach each other, and it falls monotonically
rep = cascade.report(motor_mod.get("2207-drone"), "2207-drone", current_bandwidth_hz=1000.0,
                     ratios=(1.0, 2.0, 3.0, 5.0, 10.0, 20.0))
pms = [r["phase_margin_deg"] for r in rep["rows"]]
# 30b. the same ratio, stepped small enough that the current limit never clips: the ring the
# hundred-radian step hides, and the inner loop's own peaking that explains it
_ss_motor = motor_mod.get("2207-drone")
_ss_rows = cascade.small_step_rows(_ss_motor, current_bandwidth_hz=1000.0)
_ss_at = {r["ratio"]: r for r in _ss_rows}
check("the small-step response is the loop's and not the step's: a hundredth of the reference gives "
      "the same overshoot and the same sign changes",
      abs(cascade.small_step_one(_ss_motor, 1000.0, 1.0, w_ref=0.01)["overshoot_pct"]
          - _ss_at[1.0]["overshoot_pct"]) < 1e-6
      and cascade.small_step_one(_ss_motor, 1000.0, 1.0, w_ref=0.01)["zero_crossings"]
      == _ss_at[1.0]["zero_crossings"],
      (_ss_at[1.0]["overshoot_pct"], cascade.small_step_one(_ss_motor, 1000.0, 1.0, w_ref=0.01)["overshoot_pct"]))
check("at parity the cascade rings, and by 10:1 it does not",
      _ss_at[1.0]["overshoot_pct"] > 100.0 and _ss_at[1.0]["zero_crossings"] > 50
      and _ss_at[10.0]["zero_crossings"] == 0 and _ss_at[20.0]["zero_crossings"] == 0
      and _ss_at[10.0]["overshoot_pct"] < 0.01,
      [(r["ratio"], r["overshoot_pct"], r["zero_crossings"]) for r in _ss_rows])
check("the ring falls away as the loops separate, and is gone by the design rule",
      all(a["zero_crossings"] >= b["zero_crossings"] for a, b in zip(_ss_rows, _ss_rows[1:]))
      and all(a["overshoot_pct"] > b["overshoot_pct"] for a, b in zip(_ss_rows, _ss_rows[3:])),
      [(r["ratio"], round(r["overshoot_pct"], 4), r["zero_crossings"]) for r in _ss_rows])
_inner = {r["fraction"]: r for r in cascade.inner_response_rows(_ss_motor, 1000.0)}
check("the clocked inner loop peaks where the first-order lag only rolls off",
      _inner[1.5]["clocked_gain"] > 1.3 and _inner[1.5]["lag_gain"] < 0.6
      and _inner[1.5]["clocked_phase_deg"] < _inner[1.5]["lag_phase_deg"],
      (_inner[1.5]["clocked_gain"], _inner[1.5]["lag_gain"]))
check("the small-step table's margin column is the published cascade table's margin",
      all(abs(_ss_at[r["ratio"]]["phase_margin_deg"] - r["phase_margin_deg"]) < 1e-9
          for r in cascade.report(_ss_motor, "2207-drone", current_bandwidth_hz=1000.0,
                                  ratios=cascade.RATIOS)["rows"]),
      [(r["ratio"], r["phase_margin_deg"]) for r in _ss_rows])
_ss_readme = pathlib.Path(__file__).resolve().parents[1].joinpath("README.md").read_text()
check("the README carries the small-step table and the inner loop's own response verbatim",
      cascade.small_step_markdown(_ss_rows) in _ss_readme
      and cascade.inner_response_markdown(cascade.inner_response_rows(_ss_motor, 1000.0)) in _ss_readme)

check("a closer cascade ratio costs phase margin", pms[0] < pms[1] < pms[2] < pms[3] < pms[4] < pms[5],
      ["%.1f" % p for p in pms])
check("the 10:1 design rule keeps a healthy margin", pms[4] > 70.0, "%.1f deg" % pms[4])
check("parity between the loops is marginal, not unstable", 15.0 < pms[0] < 40.0, "%.1f deg" % pms[0])

# 31. the time domain disagrees with the margin about how much the ratio matters: a faster outer loop
# rejects the load step better, even as its margin falls
dips = [r["load_dip_pct"] for r in rep["rows"]]
check("a slower speed loop loses more speed to the same load step", dips[-1] > dips[3] > dips[0],
      ["%.1f%%" % d for d in dips])

# 32. the current limit clamps the reference, so the current overshoots it at every ratio
peaks = [r["peak_current_a"] for r in rep["rows"]]
check("the peak current is above the reference limit at every ratio", min(peaks) > 10.0,
      "min %.2f A" % min(peaks))

# 33. the d axis: the default is still the single-axis model, so every committed result stands
one_axis = sim.sim_speed_step(m, 1000.0, 40.0, w_ref=300.0, t_end=0.05, i_max=4.0)
check("the default speed step is still single-axis", one_axis["two_axis"] is False
      and "id" not in one_axis["trace"][-1], str(one_axis["two_axis"]))

# 34. wiring check: with a d PI holding id at zero, the two-axis plant reproduces the q-only one
kw = dict(w_ref=300.0, t_end=0.30, i_max=4.0, load_torque_step=0.020)
q_only = sim.sim_speed_step(m, 1000.0, 40.0, **kw)["trace"][-1]
dec = sim.sim_speed_step(m, 1000.0, 40.0, two_axis=True, d_control="pi", **kw)["trace"][-1]
check("a d PI makes the two-axis plant agree with the single-axis one",
      abs(dec["w"] - q_only["w"]) < 0.5 and abs(dec["id"]) < 0.02,
      "%.1f vs %.1f rad/s, id %.3f" % (q_only["w"], dec["w"], dec["id"]))

# 35. left alone, the d current settles where the plant equations say it does
drift = sim.sim_speed_step(m, 1000.0, 40.0, w_ref=300.0, t_end=0.30, i_max=6.0,
                           load_torque_step=0.020, two_axis=True)["trace"][-1]
predicted = coupling.steady_state_d_current(m, drift["i"], m["pole_pairs"] * drift["w"])
check("the uncontrolled d current settles at we L iq / R", drift["id"] > 1.0
      and abs(drift["id"] - predicted) < 0.35 * abs(predicted),
      "%.2f A, plant says %.2f" % (drift["id"], predicted))

# 36. the limit is on the vector, so the q axis cannot spend the d axis's current as well. The
# reference is clamped, not the current: the same overshoot the single-axis model has against iq
# shows up here against the vector magnitude, so the check is on the settling point and on the size
# of the overshoot rather than on the peak.
settled, peaks = [], []
for d_control in ("none", "pi"):
    tr = sim.sim_speed_step(m, 1000.0, 40.0, w_ref=300.0, t_end=0.20, i_max=3.6,
                            load_torque_step=0.020, two_axis=True,
                            d_control=d_control)["trace"]
    mags = [(p["i"] ** 2 + p["id"] ** 2) ** 0.5 for p in tr]
    settled.append(mags[-1])
    peaks.append(max(mags))
check("the two-axis runs settle on the vector current limit", max(settled) <= 3.6 * 1.01,
      ["%.3f A" % v for v in settled])
check("the vector current overshoots the limit by less than 40%", max(peaks) < 3.6 * 1.4,
      ["%.2f A" % v for v in peaks])

# 37. and the whole point: what the single-axis model cannot see
rep_speed = coupling.speed_comparison(m)
one, drift_case, fixed = rep_speed["cases"]
check("the missing d axis costs speed at the current limit",
      drift_case["final_w"] < one["final_w"] - 5.0,
      "%.1f vs %.1f rad/s" % (drift_case["final_w"], one["final_w"]))
check("the missing d axis costs copper loss too",
      drift_case["copper_loss_w"] > one["copper_loss_w"],
      "%.2f vs %.2f W" % (drift_case["copper_loss_w"], one["copper_loss_w"]))
check("decoupling recovers the single-axis answer", abs(fixed["final_w"] - one["final_w"]) < 0.5,
      "%.1f vs %.1f rad/s" % (fixed["final_w"], one["final_w"]))
check("the speed comparison renders a table", "copper loss" in coupling.speed_markdown(rep_speed)
      and "no d controller" in coupling.speed_markdown(rep_speed))

# 38. how the gap closes as the current limit opens: the drift costs speed only while the budget binds
sweep = coupling.limit_sweep(m)
shortfalls = [r["shortfall_pct"] for r in sweep["rows"]]
check("a tighter current limit makes the missing d axis cost more speed",
      shortfalls[0] > shortfalls[2] > 0.0,
      ["%.1f%%" % v for v in shortfalls])
check("the shortfall goes to zero once the budget is loose enough", min(shortfalls) <= 1.0,
      "min %.1f%%" % min(shortfalls))
safe = sweep["safe_from_a"]
at_safe = next(r for r in sweep["rows"] if r["i_max_a"] == safe)
check("at the safe limit the two runs reach the same speed",
      abs(at_safe["no_d_control_w"] - at_safe["single_axis_w"]) < 0.5,
      "%.1f vs %.1f rad/s" % (at_safe["no_d_control_w"], at_safe["single_axis_w"]))
check("the drift still costs copper loss where it costs no speed",
      at_safe["copper_loss_w"] > at_safe["single_axis_loss_w"],
      "%.2f vs %.2f W" % (at_safe["copper_loss_w"], at_safe["single_axis_loss_w"]))
check("the limit sweep renders a table", "copper loss" in coupling.limit_sweep_markdown(sweep)
      and "%.1f A" % safe in coupling.limit_sweep_markdown(sweep))

# 39. the design table in the README is a claim about 36 numbers, so it is checked against the code
from focsim.__main__ import design_one
readme_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "README.md")
readme = open(readme_path).read()
table = readme[readme.index("## Design table"):readme.index("The servo row carries a warning")]
rows_md = [l for l in table.splitlines() if l.startswith("|")][2:]
mismatches = []
checked = 0
for line in rows_md:
    cells = [c.strip() for c in line.strip("|").split("|")]
    name = cells[0]
    match = next((k for k in motor_mod.EXAMPLES if motor_mod.EXAMPLES[k]["label"].startswith(name)),
                 None)
    if match is None:
        mismatches.append("%s: no motor with that label" % name)
        continue
    d = design_one(match)
    mo, ci = d["motor"], d["current_loop"]
    want = [
        ("R mOhm", cells[1], mo["R_ohm"] * 1000.0),
        ("L uH", cells[2], mo["L_uh"]),
        ("ke", cells[3], mo["ke"]),
        ("Vdc", cells[4], float(mo["vdc_v"])),
        ("bw", cells[5].replace(" Hz", ""), ci["design_bandwidth_hz"]),
        ("Kp", cells[6], ci["Kp_v_per_a"]),
        ("Ki", cells[7], ci["Ki_v_per_a_s"]),
        ("PM ideal", cells[8].replace(" deg", ""), ci["phase_margin_ideal_deg"]),
        ("PM with delay", cells[9].replace(" deg", ""), ci["phase_margin_deg"]),
        ("rise", cells[10].replace(" us", ""), ci["rise_s"] * 1e6),
        ("overshoot", cells[11].replace("%", ""), ci["overshoot_pct"]),
        ("max bw", cells[12].split(" ")[0],
         ci["max_bandwidth_10pct_overshoot"]["bandwidth_hz"]),
    ]
    for label, printed, actual in want:
        checked += 1
        try:
            pv = float(printed)
        except ValueError:
            mismatches.append("%s %s: %r is not a number" % (name, label, printed))
            continue
        # the README rounds, so compare at the precision it prints: half a unit in the last place
        decimals = len(printed.split(".")[1]) if "." in printed else 0
        tol = 0.505 * 10.0 ** (-decimals)
        if abs(pv - float(actual)) > tol:
            mismatches.append("%s %s: README %s, code %.4f" % (name, label, printed, actual))
    if ("voltage limited" in cells[12]) != bool(ci["max_bandwidth_10pct_overshoot"]["voltage_limited"]):
        mismatches.append("%s max bw: the voltage-limited note disagrees with the code" % name)
check("the README design table matches the code", not mismatches,
      "%d numbers checked, %s" % (checked, mismatches[:6]))

# 40. a stale speed measurement costs overshoot, and the cost grows with the loop's bandwidth
delay = cascade.speed_delay_sweep(m, bandwidths=(40.0, 320.0), delay_ms=2.0)
costs = [r["cost_pct"] for r in delay["rows"]]
check("a stale speed measurement costs overshoot", costs[-1] > 3.0, "%.1f points" % costs[-1])
check("the cost grows with the speed bandwidth", costs[-1] > costs[0],
      ["%.1f" % c for c in costs])
clean = cascade.speed_delay_sweep(m, bandwidths=(80.0,), delay_ms=0.0)
check("no delay reproduces the clean run", abs(clean["rows"][0]["cost_pct"]) < 1e-9,
      "%.3f" % clean["rows"][0]["cost_pct"])
check("the delay sweep renders a table",
      "stale" in cascade.speed_delay_markdown(delay)
      and "speed-loop periods" in cascade.speed_delay_markdown(delay))

# 41. the standstill assumption is load bearing: off it the fit refuses rather than biasing R
still = autotune.fit_step(autotune.record_step(m))
check("at standstill the fit recovers R", still is not None
      and abs(still["R_ohm"] - m["R_ohm"]) / m["R_ohm"] < 0.01,
      "%.4f vs %.4f" % (still["R_ohm"], m["R_ohm"]) if still else "no fit")
running = {we: autotune.fit_step(autotune.record_step(m, we_rad_s=we))
           for we in (200.0, 700.0)}
check("off standstill the fit returns nothing rather than a biased R",
      all(v is None for v in running.values()),
      {k: ("fit" if v else "none") for k, v in running.items()})
check("the recording says which frequency it was made at",
      autotune.record_step(m, we_rad_s=700.0)["we_rad_s"] == 700.0
      and autotune.record_step(m)["we_rad_s"] == 0.0)

# the CLI has to reach the standstill refusal too, not just the library
import argparse as _argparse
from focsim import __main__ as _cli


def _autotune_args(we_hz, motors=("2207-drone",)):
    return _argparse.Namespace(we_hz=we_hz, motors=list(motors), noise=[0.0], json=False,
                               bandwidth=800.0, seeds=10)


_cli_rows = _cli.cmd_autotune(_autotune_args([0.0, 200.0]))
check("the CLI fits a standstill step", _cli_rows[0]["fit"] and abs(_cli_rows[0]["R_ohm"] - 0.12) < 0.002,
      _cli_rows[0])
check("and the same step at 200 Hz comes back with no fit",
      not _cli_rows[1]["fit"] and _cli_rows[1]["R_ohm"] is None, _cli_rows[1])
_cli_turning = _cli.cmd_autotune(_autotune_args([0.0, 700.0], motors=("5065-hub",)))
check("the CLI recording reports the frequency it was made at",
      all(abs(r["recording_we_hz"] - r["we_hz"]) < 1e-9 for r in _cli_turning),
      [(r["we_hz"], r["recording_we_hz"]) for r in _cli_turning])

# the coupled fit: the same recording, a model that keeps the d axis
_mo = motor_mod.EXAMPLES["2207-drone"]
_rec700 = autotune.record_step(_mo, noise_a=0.05, seed=3, we_rad_s=700.0 * 2.0 * math.pi)
_c700 = autotune.fit_step_coupled(_rec700, _mo["ke"])
check("the coupled fit recovers R at 700 Hz within 1%",
      abs(_c700["R_ohm"] - _mo["R_ohm"]) / _mo["R_ohm"] < 0.01, _c700["R_ohm"])
check("and L within 2%",
      abs(_c700["L_h"] - _mo["L_uh"] * 1e-6) / (_mo["L_uh"] * 1e-6) < 0.02, _c700["L_h"] * 1e6)
_rec200 = autotune.record_step(_mo, noise_a=0.05, seed=4, we_rad_s=200.0 * 2.0 * math.pi)
check("where the first-order fit refuses, the coupled one still answers",
      autotune.fit_step(_rec200) is None
      and abs(autotune.fit_step_coupled(_rec200, _mo["ke"])["R_ohm"] - _mo["R_ohm"])
      / _mo["R_ohm"] < 0.01)

# 41. what the control rate costs: the README table, the committed file and the code agree
from focsim.__main__ import rate_sweep
_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_sweep = rate_sweep(motor_mod.get("2207-drone"))
_bw = [r["bandwidth_hz"] for r in _sweep["rows"]]
check("halving the control rate halves the loop that can be closed",
      _bw[1] <= 0.6 * _bw[0] and _bw[2] <= 0.6 * _bw[1] and _bw[3] <= 0.7 * _bw[2],
      ["%.0f" % b for b in _bw])
check("and the delay-bandwidth product stays near 0.07",
      all(0.05 <= r["delay_bandwidth_product"] <= 0.09 for r in _sweep["rows"]),
      ["%.3f" % r["delay_bandwidth_product"] for r in _sweep["rows"]])
_committed = json.load(open(os.path.join(_root, "results", "rate_sweep.json")))
check("the committed rate sweep is the one the code runs",
      [(r["fsw_hz"], r["bandwidth_hz"]) for r in _committed["rows"]]
      == [(r["fsw_hz"], r["bandwidth_hz"]) for r in _sweep["rows"]],
      [r["bandwidth_hz"] for r in _committed["rows"]])
_sec = readme[readme.index("### What the control rate costs"):readme.index("Bandwidth is not the only thing")]
_rows = [l for l in _sec.splitlines() if l.startswith("|")][2:]
check("the README rate table has one row per control rate", len(_rows) == len(_committed["rows"]),
      len(_rows))
_bad = []
for line, row in zip(_rows, _committed["rows"]):
    cells = [c.strip() for c in line.strip("|").split("|")]
    pairs = [("fsw kHz", cells[0].replace(" kHz", ""), row["fsw_hz"] / 1000.0),
             ("delay us", cells[1].replace(" us", ""), row["delay_us"]),
             ("bandwidth Hz", cells[2].replace(" Hz", ""), row["bandwidth_hz"]),
             ("margin deg", cells[3].replace(" deg", ""), row["phase_margin_deg"]),
             ("product", cells[4], row["delay_bandwidth_product"])]
    for label, printed, actual in pairs:
        dec = len(printed.split(".")[1]) if "." in printed else 0
        if abs(float(printed) - float(actual)) > 0.505 * 10.0 ** (-dec):
            _bad.append("%s %s: README %s, code %.4f" % (label, cells[0], printed, actual))
check("the README rate table matches the committed sweep", not _bad, _bad[:4])
_ov100 = sim.unavoidable_overshoot_a(motor_mod.get("2207-drone"), delay_samples=2, fsw=20000.0)
_ov800 = sim.unavoidable_overshoot_a(motor_mod.get("2207-drone"), delay_samples=2, fsw=2500.0)
check("the peak a clamp cannot prevent scales with the delay",
      abs(_ov800 / _ov100 - 8.0) < 0.01 and 21.0 < _ov100 < 22.0,
      "%.1f A at 100 us, %.0f A at 800 us" % (_ov100, _ov800))
check("and the README quotes those two currents",
      "21.6 A at 100 us" in readme and "172 A at 800 us" in readme)


# 42. ke is V per mechanical rad/s: the steady-state modules and the simulation must agree on it
# (an earlier version of fieldweakening and coupling multiplied it by the electrical frequency, which
# overstated the back-EMF by the pole-pair count and put the base speed seven times too low)
_convention_bad = []
for _name in sorted(motor_mod.EXAMPLES):
    _mo = motor_mod.get(_name)
    _p = _mo["pole_pairs"]
    _wm = 300.0                      # mechanical rad/s
    _we = _p * _wm                   # the electrical frequency that goes with it
    _v = fw.voltage(_mo, 0.0, 2.0, _we)
    # vq = R iq + we L id + ke wm, with id = 0, so the back-EMF term is ke times mechanical speed
    if abs(_v["vq"] - (_mo["R"] * 2.0 + _mo["ke"] * _wm)) > 1e-9:
        _convention_bad.append((_name, _v["vq"], _mo["R"] * 2.0 + _mo["ke"] * _wm))
check("the steady-state voltage uses ke per mechanical rad/s", not _convention_bad,
      _convention_bad)

_mo = motor_mod.get("5065-hub")
_we_base = fw.max_we_without_field_weakening(_mo, 5.0)
check("the base speed is the exact root, so the bus is used up there",
      abs(fw.voltage(_mo, 0.0, 5.0, _we_base)["mag"] - _mo["vmax"]) < 1e-6 * _mo["vmax"],
      fw.voltage(_mo, 0.0, 5.0, _we_base)["mag"])
_wrong = dict(_mo)
_wrong["ke"] = _mo["ke"] * _mo["pole_pairs"]
check("the electrical convention this package used to have was pole_pairs too low",
      fw.max_we_without_field_weakening(_wrong, 5.0) < _we_base / 3.0,
      (fw.max_we_without_field_weakening(_wrong, 5.0), _we_base))
check("and the coupling bus ceiling is the same root, linearly estimated",
      abs(coupling.max_electrical_hz(_mo, 5.0) - fw.linear_estimate_we(_mo, 5.0) / (2 * math.pi))
      < 1e-9)

# the d integrator stops charging while its command is at the rail: the same rule as the q loop, so a
# run above the bus ceiling does not wind up. There the d command is pinned for the whole run, so the
# integrator's value must not depend on how long the run is.
_drone = motor_mod.get("2207-drone")
_short = coupling.simulate(_drone, 1000.0, iq_ref=5.0, we_hz=7547.0, t_end=0.002, decoupled=True)
_long = coupling.simulate(_drone, 1000.0, iq_ref=5.0, we_hz=7547.0, t_end=0.006, decoupled=True)
check("the d integrator stops charging while its command is at the rail",
      abs(_short.get("integ_d", float("nan")) - _long.get("integ_d", float("nan"))) < 1e-9,
      (_short.get("integ_d"), _long.get("integ_d")))

# the coupling table in the README is a hand-copied block; check it against the live report, row by
# row, because it had already drifted by a sign of zero that varies between machines
_mo = motor_mod.get("5065-hub")
_live_rows = [l for l in coupling.report(_mo).splitlines() if l.startswith("| ")]
_text = open(__file__.rsplit("/", 2)[0] + "/README.md").read()
_start = _text.index("| electrical frequency | d-axis current, no decoupling |")
_readme_rows = [l for l in _text[_start:].split("\n\n")[0].splitlines() if l.startswith("| ")]
check("the README coupling table is the table the command prints",
      _readme_rows == _live_rows, [(a, b) for a, b in zip(_readme_rows, _live_rows) if a != b])

# the other two hand-copied tables in the same section are held to the same rule
_mo = motor_mod.get("2207-drone")
_speed_live = [l for l in coupling.speed_markdown(
    coupling.speed_comparison(_mo, current_bandwidth_hz=1000.0, i_max=4.0,
                              load_torque_step=0.020)).splitlines() if l.startswith("| ")]
_start = _text.index("| how the cascade is run |")
_speed_readme = [l for l in _text[_start:].split("\n\n")[0].splitlines() if l.startswith("| ")]
check("the README speed comparison is the table the command prints",
      _speed_readme == _speed_live, [(a, b) for a, b in zip(_speed_readme, _speed_live) if a != b])

_limit_live = [l for l in coupling.limit_sweep_markdown(
    coupling.limit_sweep(_mo, load_torque_step=0.020)).splitlines() if l.startswith("| ")]
_start = _text.index("| current limit |")
_limit_readme = [l for l in _text[_start:].split("\n\n")[0].splitlines() if l.startswith("| ")]
check("the README current-limit sweep is the table the command prints",
      _limit_readme == _limit_live, [(a, b) for a, b in zip(_limit_readme, _limit_live) if a != b])


# the late-measurement table in the README is hand-copied, so it is checked row by row against the code
_fb_rows = sensing.feedback_delay_table(motor_mod.get("2207-drone"), 700.0)
_fb_md = sensing.feedback_delay_markdown(_fb_rows, "2207-drone", 700.0)
_readme = open(__file__.rsplit("/", 2)[0] + "/README.md").read()
check("the README carries the late-measurement table verbatim", _fb_md in _readme,
      "table missing from README" if _fb_md not in _readme else "")


# simulate() reports the state at the end of the run, not the last trace sample: the trace is written
# every second control period, so a short run used to report a state up to 100 us early, which is what
# made the python and browser models look different at sub-millisecond horizons
_mo = motor_mod.get("2207-drone")
_a = coupling.simulate(_mo, 1000.0, iq_ref=5.0, we_hz=7547.0, t_end=0.00005, decoupled=True)
_b = coupling.simulate(_mo, 1000.0, iq_ref=5.0, we_hz=7547.0, t_end=0.0001, decoupled=True)
check("a short run reports its own final state, not the last trace sample",
      abs(_a["id_final"] - _b["id_final"]) > 1.0, (_a["id_final"], _b["id_final"]))

# the same stale current reading, one level up: the cascade tolerates two control periods and then
# falls off a cliff, which is what a 10:1 bandwidth ratio buys
_cas0 = sim.sim_speed_step(motor_mod.get("2207-drone"), 1000.0, 100.0, t_end=0.05)
_cas0b = sim.sim_speed_step(motor_mod.get("2207-drone"), 1000.0, 100.0, t_end=0.05,
                            current_feedback_delay_samples=0)
check("no current-measurement delay leaves the cascade trace identical",
      _cas0["trace"] == _cas0b["trace"])
_rep_cas = cascade.current_delay_sweep(motor_mod.get("2207-drone"))
_rows_cas = _rep_cas["rows"]
check("two periods of stale current cost the cascade nothing measurable",
      abs(_rows_cas[2]["rise_s"] - _rows_cas[0]["rise_s"]) < 0.05 * _rows_cas[0]["rise_s"]
      and abs(_rows_cas[2]["dip_pct"] - _rows_cas[0]["dip_pct"]) < 0.2,
      "%.4f vs %.4f s" % (_rows_cas[2]["rise_s"], _rows_cas[0]["rise_s"]))
check("four periods of stale current break the speed loop",
      _rows_cas[4]["rise_s"] is None or _rows_cas[4]["rise_s"] > 2 * _rows_cas[0]["rise_s"],
      _rows_cas[4]["rise_s"])
_cas_md = cascade.current_delay_markdown(_rep_cas)
check("the README carries the cascade current-delay table verbatim", _cas_md in _readme,
      "table missing from README" if _cas_md not in _readme else "")

# the page in the repository has to be the page the builder writes, or the README advertises a demo
# that is not the one in the tree
import subprocess as _subprocess
import tempfile as _tempfile
with _tempfile.TemporaryDirectory() as _tmp:
    _out = os.path.join(_tmp, "index.html")
    _subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "tools", "build_demo.py"), _out],
        check=True, capture_output=True)
    _fresh = open(_out, encoding="utf-8").read()
_committed = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "demo", "index.html"), encoding="utf-8").read()
check("demo/index.html is what tools/build_demo.py writes", _fresh == _committed)

# every command the README documents has to parse against the CLI it documents. This is the class of
# defect that has shipped twice in this series: a flag renamed in the code, the README left behind.
import shlex as _shlex
from focsim.__main__ import build_parser as _build_parser
_parser = _build_parser()
_doc_cmds = []
for _block in re.findall(r"```bash\n(.*?)```", _readme, re.S):
    for _line in _block.replace("\\\n", " ").strip().splitlines():
        _line = _line.split("#")[0].strip()
        if _line.startswith("python3 -m focsim "):
            _doc_cmds.append(_line.split(">")[0].strip())        # drop shell redirects
_rejected = []
for _c in _doc_cmds:
    try:
        _parser.parse_args(_shlex.split(_c)[3:])
    except SystemExit:
        _rejected.append(_c)
check("every focsim command in the README parses", not _rejected, _rejected[:3])
check("and the scan actually found the commands", len(_doc_cmds) >= 20, len(_doc_cmds))

# the cascade with sense noise: the default is unchanged, the noise shows up in both loops, and the
# README carries the table the command prints
_cn0 = sim.sim_speed_step(motor_mod.get("2207-drone"), 1000.0, 100.0, t_end=0.05)
_cn0b = sim.sim_speed_step(motor_mod.get("2207-drone"), 1000.0, 100.0, t_end=0.05, noise_a=0.0)
check("no sense noise leaves the cascade trace identical", _cn0["trace"] == _cn0b["trace"])
_rep_noise = cascade.noise_sweep(motor_mod.get("2207-drone"))
_r = _rep_noise["rows"]
check("sense noise shows up as current ripple in the cascade",
      _r[1]["current_ripple_a"] > 10 * max(_r[0]["current_ripple_a"], 1e-9),
      "%.3f vs %.3f A" % (_r[1]["current_ripple_a"], _r[0]["current_ripple_a"]))
check("and the load dip does not move with it",
      abs(_r[1]["load_dip_pct"] - _r[0]["load_dip_pct"]) < 0.5,
      "%.1f%% vs %.1f%%" % (_r[1]["load_dip_pct"], _r[0]["load_dip_pct"]))
check("the README carries the cascade noise table verbatim",
      cascade.noise_markdown(_rep_noise) in _readme)

# --- a finite duty resolution: the bridge cannot apply the voltage the PI asked for
_mo = motor_mod.get("2207-drone")
_r_duty = sim.duty_sweep(_mo)
_duty_rows = {r["duty_bits"]: r for r in _r_duty["rows"]}
check("with no duty resolution the current loop still sits on the reference",
      abs(_duty_rows[None]["current_ripple_a"]) < 1e-4
      and abs(_duty_rows[None]["offset_ma"]) < 0.05,
      "ripple %.2e, offset %+.2e mA" % (_duty_rows[None]["current_ripple_a"],
                                        _duty_rows[None]["offset_ma"]))
check("a coarser duty is more ripple and a bigger offset off the reference",
      _duty_rows[8]["current_ripple_a"] > _duty_rows[12]["current_ripple_a"] > 0.0
      and _duty_rows[6]["offset_ma"] > _duty_rows[8]["offset_ma"] > 0.0,
      "ripple 12/8 bits %.4f/%.4f A, offset 8/6 bits %+.1f/%+.1f mA"
      % (_duty_rows[12]["current_ripple_a"], _duty_rows[8]["current_ripple_a"],
         _duty_rows[8]["offset_ma"], _duty_rows[6]["offset_ma"]))
_duty_tr = sim.sim_current_step(_mo, 700.0, i_ref=5.0, t_end=0.002, duty_bits=8)
_step = 2.0 * _mo["vmax"] / (2 ** 8)
check("the voltage the winding sees is a duty count, not the PI's number",
      all(abs(p["v"] / _step - round(p["v"] / _step)) < 1e-9 for p in _duty_tr["trace"])
      and any(abs(p["v"]) > 0.0 for p in _duty_tr["trace"]),
      "step %.4f V over %d samples" % (_step, len(_duty_tr["trace"])))

_rip = sim.ripple_peak_to_peak(_mo, 5.0, fsw=20000.0)
check("the switching ripple is the closed form, at the duty the winding needs",
      abs(_rip["duty"] - 0.5357) < 0.001 and abs(_rip["ripple_pp_a"] - 4.64) < 0.01,
      "duty %.4f, ripple %.3f A" % (_rip["duty"], _rip["ripple_pp_a"]))
check("and the README carries that ripple table verbatim",
      sim.ripple_markdown(_mo) in _readme)

_be = autotune.bus_error_sweep(_mo)
_be_rows = {round(r["bus_error_frac"], 3): r for r in _be["rows"]}
check("a wrong bus scales R and L together and leaves the fit looking consistent",
      abs(_be_rows[0.0]["r_error_pct"]) < 1.0
      and -6.0 < _be_rows[0.05]["r_error_pct"] < -3.5
      and abs(_be_rows[0.05]["l_error_pct"] - _be_rows[0.05]["r_error_pct"]) < 0.5,
      "R %+.1f%% / L %+.1f%% at 5%%" % (_be_rows[0.05]["r_error_pct"],
                                        _be_rows[0.05]["l_error_pct"]))
check("and the README carries that table verbatim",
      autotune.bus_error_markdown(_be) in _readme)

check("a coarse duty costs accuracy, not the loop's dynamics",
      all(r["rise_s"] is not None and abs(r["rise_s"] - _duty_rows[None]["rise_s"]) < 1e-6
          for r in _r_duty["rows"])
      and _duty_rows[6]["overshoot_pct"] < 1.25 * _duty_rows[None]["overshoot_pct"],
      "overshoot %.1f%% -> %.1f%%"
      % (_duty_rows[None]["overshoot_pct"], _duty_rows[6]["overshoot_pct"]))

check("the README carries the duty-resolution table verbatim",
      sim.duty_markdown(_r_duty) in _readme)

# --- whether the bus has the volts the loop design assumed
_need_rows = []
for _n in sorted(motor_mod.EXAMPLES):
    _m = motor_mod.get(_n)
    _need = sim.headroom_requirement(_m, 700.0, 5.0)
    _need.update({"motor": _m["label"], "bus_v": _m["vdc_v"], "bandwidth_hz": 700.0, "i_ref": 5.0})
    _need_rows.append(_need)
_servo = [r for r in _need_rows if "servo" in r["motor"]][0]
check("the servo motor's design asks for more volts than its own bus has",
      _servo["fraction"] > 1.2, "%.0f%% of vmax" % (100.0 * _servo["fraction"]))
check("while the other two designs sit in a fraction of theirs",
      max(r["fraction"] for r in _need_rows if r is not _servo) < 0.25,
      "max %.0f%%" % (100.0 * max(r["fraction"] for r in _need_rows if r is not _servo)))
_bs = sim.bus_sweep(motor_mod.get("servo-small"), 700.0, i_ref=5.0)
check("a sagged bus costs the rise time first and the reference after that",
      _bs["rows"][0]["rise_s"] < _bs["rows"][2]["rise_s"]
      and abs(_bs["rows"][0]["final_error_ma"]) < 5.0
      and _bs["rows"][-1]["settled_a"] < 0.9 * 5.0,
      "rise %.0f -> %.0f us, settles %.2f A at %.1f V"
      % (1e6 * _bs["rows"][0]["rise_s"], 1e6 * _bs["rows"][2]["rise_s"],
         _bs["rows"][-1]["settled_a"], _bs["rows"][-1]["bus_v"]))
check("and the README carries both bus tables verbatim",
      sim.requirement_markdown(_need_rows) in _readme and sim.bus_markdown(_bs) in _readme)

# --- the switching cycle itself: the duty, the dead time, and small currents
_sw = switching.report(motor_mod.get("servo-small"))
_sw_small = {round(r["i_ref"], 2): r for r in _sw["small"]}
_sw_speed = {round(r["rpm"]): r for r in _sw["speed"]}
check("with volts to spare the closed loop absorbs the dead time",
      abs(_sw_small[5.0]["change_ma"]) < 20.0 and abs(_sw_small[0.05]["change_ma"]) < 20.0,
      "%+.0f mA at 5 A, %+.0f mA at 0.05 A" % (_sw_small[5.0]["change_ma"],
                                               _sw_small[0.05]["change_ma"]))
check("at a small reference the ripple is bigger than the reference itself",
      _sw_small[0.2]["ripple_pp_a"] > 0.2 and abs(_sw_small[0.2]["dead_a"]) > 0.1,
      "ripple %.2f A, settled %.3f A on 0.2 A" % (_sw_small[0.2]["ripple_pp_a"],
                                                   _sw_small[0.2]["dead_a"]))
check("and once the duty is past the rail the same dead time costs hundreds of mA",
      _sw_speed[3820]["duty"] > 1.0 and _sw_speed[3820]["change_ma"] < -200.0,
      "duty %.2f, %+.0f mA" % (_sw_speed[3820]["duty"], _sw_speed[3820]["change_ma"]))
_sw_phase = {round(ph, 2): {round(x["i_ref"], 2): x for x in _sw["sample"]
                             if round(x["phase"], 2) == round(ph, 2)}
             for ph in (0.0, 0.5, 1.0)}
check("the measurement instant is worth about half the ripple and changes sign",
      abs(_sw_phase[0.0][5.0]["settled_a"] - _sw_phase[1.0][5.0]["settled_a"]) > 0.4
      and _sw_phase[0.0][5.0]["error_ma"] > 150.0 and _sw_phase[1.0][5.0]["error_ma"] < -150.0,
      "%.3f A at the start, %.3f A at the end of the on interval"
      % (_sw_phase[0.0][5.0]["settled_a"], _sw_phase[1.0][5.0]["settled_a"]))
check("and sampling at the middle of the on interval is the honest one",
      abs(_sw_phase[0.5][5.0]["error_ma"]) < 20.0 and abs(_sw_phase[0.5][1.0]["error_ma"]) < 20.0,
      "%+.0f mA at 5 A, %+.0f mA at 1 A"
      % (_sw_phase[0.5][5.0]["error_ma"], _sw_phase[0.5][1.0]["error_ma"]))
check("the diode stopping the current at zero is worth no more than a milliamp here",
      all(abs(r["change_ma"]) <= 5.0 for r in _sw["reverse"]),
      "range %+.0f to %+.0f mA" % (min(r["change_ma"] for r in _sw["reverse"]),
                                   max(r["change_ma"] for r in _sw["reverse"])))
_sw_blank = {}
for _r in _sw["blanking"]:
    _sw_blank[(_r["i_ref"], _r["phase"], _r["blanking_s"])] = _r
check("blanking moves an edge sample toward the mean and leaves a centre sample alone",
      _sw_blank[(5.0, 0.0, 5e-6)]["settled_a"] < _sw_blank[(5.0, 0.0, 0.0)]["settled_a"]
      and abs(_sw_blank[(5.0, 0.5, 5e-6)]["settled_a"] - _sw_blank[(5.0, 0.5, 0.0)]["settled_a"]) < 1e-9,
      "%.3f -> %.3f A at the edge, %.3f A in the middle"
      % (_sw_blank[(5.0, 0.0, 0.0)]["settled_a"], _sw_blank[(5.0, 0.0, 5e-6)]["settled_a"],
         _sw_blank[(5.0, 0.5, 5e-6)]["settled_a"]))
check("and blanking never reaches a centre-aligned sample at this duty",
      not _sw_blank[(5.0, 0.5, 5e-6)]["sample_blanked"]
      and _sw_blank[(5.0, 0.0, 1e-6)]["sample_blanked"],
      "edge sample pushed at 1 us, centre sample untouched at 5 us")
_sw_filt = {(r["bandwidth_hz"], r["sense_tau_s"]): r for r in _sw["filter"]}
check("a sense filter is invisible to a slow loop and eats a fast one",
      _sw_filt[(700.0, 200e-6)]["ripple_pp_a"] < 1.3 * _sw_filt[(700.0, 0.0)]["ripple_pp_a"]
      and _sw_filt[(3000.0, 200e-6)]["ripple_pp_a"] > 4.0 * _sw_filt[(3000.0, 0.0)]["ripple_pp_a"],
      "%.2f -> %.2f A at 700 Hz, %.2f -> %.2f A at 3 kHz"
      % (_sw_filt[(700.0, 0.0)]["ripple_pp_a"], _sw_filt[(700.0, 200e-6)]["ripple_pp_a"],
         _sw_filt[(3000.0, 0.0)]["ripple_pp_a"], _sw_filt[(3000.0, 200e-6)]["ripple_pp_a"]))
check("and the settled mean survives the filter even where the ripple does not",
      all(abs(r["error_ma"]) < 150.0 for r in _sw["filter"]),
      "worst %+.0f mA" % max(_sw["filter"], key=lambda r: abs(r["error_ma"]))["error_ma"])
check("the README carries the switching tables verbatim",
      switching.to_markdown(_sw) in _readme)

check("the diode drop is small everywhere, and smaller than the dead time at the rail",
      all(abs(r["change_ma"]) < 20.0 for r in _sw["device"])
      and min(r["change_ma"] for r in _sw["device"]) > -30.0,
      "range %+.0f to %+.0f mA" % (min(r["change_ma"] for r in _sw["device"]),
                                   max(r["change_ma"] for r in _sw["device"])))

# the two clamp conventions: the vector one is what the steady-state sections solve, and it is worth
# a couple of percent, so the convention is a knob rather than a rewrite
_clamp = coupling.clamp_effect(motor_mod.get("5065-hub"))
check("clamping the vector holds the q reference to within a few percent of clamping each axis",
      0.95 < _clamp["vector_ceiling_hz"] / _clamp["per_axis_ceiling_hz"] < 1.0,
      "%.0f Hz vector against %.0f Hz per axis" % (_clamp["vector_ceiling_hz"],
                                                   _clamp["per_axis_ceiling_hz"]))
check("and the README carries the clamp table verbatim",
      coupling.clamp_effect_markdown(_clamp) in open(
          __file__.rsplit("/", 2)[0] + "/README.md").read())

# the d axis takes a reference now, and the simulated inverter clamps each axis rather than the vector
_idref = coupling.simulate(motor_mod.get("5065-hub"), 700.0, iq_ref=5.0, we_hz=600.0, t_end=0.02,
                           decoupled=True, id_ref_a=-3.0)
check("the d-axis PI holds the reference it is given",
      abs(_idref["id_final"] + 3.0) < 0.15, "held %+.2f A of -3" % _idref["id_final"])
_ana = coupling.max_electrical_hz(motor_mod.get("5065-hub"), 5.0)
_over = coupling.simulate(motor_mod.get("5065-hub"), 700.0, iq_ref=5.0, we_hz=1.2 * _ana,
                          t_end=0.02, decoupled=True)
check("and the default inverter clamps each axis, not the vector, which is why it holds above the "
      "vector limit",
      abs(_over["iq_error"]) < 0.5,
      "iq error %+.2f A at 1.2x the %.0f Hz vector limit" % (_over["iq_error"], _ana))

# the claim itself, measured on the vector rather than on the axes: the default clamp can ask the
# bridge for sqrt(2) times the bus, and the vector clamp cannot - which is what the Limits now say
_m = motor_mod.get("5065-hub")
_vmax = _m["vmax"]
#: both axes have to be asked for volts for the difference to show: with id at zero the d axis is
#: idle and the per-axis clamp is only a percent over the bus, not sqrt(2) of it
_axes = coupling.simulate(_m, 700.0, iq_ref=5.0, we_hz=1.6 * _ana, t_end=0.02, decoupled=True,
                          id_ref_a=-5.0)
_vec = coupling.simulate(_m, 700.0, iq_ref=5.0, we_hz=1.6 * _ana, t_end=0.02, decoupled=True,
                         id_ref_a=-5.0, vector_limit=True)
_peak_axes = max(math.hypot(r["vd"], r["vq"]) for r in _axes["trace"])
_peak_vec = max(math.hypot(r["vd"], r["vq"]) for r in _vec["trace"])
check("the per-axis clamp leaves the vector above the bus, and the vector clamp does not",
      _peak_axes > _vmax * 1.35 and _peak_vec <= _vmax * (1.0 + 1e-9),
      "vector %.2f V per axis against %.2f V clamped, vmax %.2f" % (_peak_axes, _peak_vec, _vmax))
check("and the vector clamp tracks the q reference at least as well, so the convention costs nothing",
      abs(_vec["iq_error"]) <= abs(_axes["iq_error"]) + 1e-9,
      "iq error %+.3f A clamped against %+.3f A per axis" % (_vec["iq_error"], _axes["iq_error"]))

# a d-axis reference other than zero: what it buys, and whether the loop can hold it
_hold = coupling.hold_reference(motor_mod.get("5065-hub"), id_refs=(0.0, -4.45, -8.66))
_reach = [r["fraction"] for r in _hold["reach"]]
check("a more negative d reference buys speed, monotonically",
      all(a < b for a, b in zip(_reach, _reach[1:])),
      ", ".join("%.2fx" % f for f in _reach))
check("the id=0 reference stops just above the ceiling the steady-state sections solve",
      1.05 < _reach[0] < 1.35, "%.2fx" % _reach[0])
check("and the d current field weakening asks for reaches nearly twice that ceiling, on 10 A",
      _reach[2] > 1.75 and abs(_hold["reach"][2]["total_a"] - 10.0) < 0.05,
      "%.2fx at %.1f A" % (_reach[2], _hold["reach"][2]["total_a"]))
check("the README carries the d-reference table verbatim",
      coupling.hold_reference_markdown(_hold) in _readme)

# saturation: a knee on the inductance takes gain away, and leaves the rest of the answer standing
_eff = fw.saturation_effect(motor_mod.get("5065-hub"), iq_a=5.0, imax_a=10.0)
_sat_rows = _eff["rows"]
_plain = fw.report(motor_mod.get("5065-hub"), "5065-hub", iq_a=5.0, imax_a=10.0)
check("a saturating inductance costs field-weakening gain, and only gain",
      _sat_rows[0]["i_sat_a"] is None
      and abs(_sat_rows[0]["top_hz"] - _plain["top_hz"]) < 1e-9
      and all(r["top_hz"] > r["base_hz"] for r in _sat_rows)
      and all(a["gain_pct"] > b["gain_pct"] for a, b in zip(_sat_rows, _sat_rows[1:])),
      ", ".join("%+.1f%%" % r["gain_pct"] for r in _sat_rows))
check("the README carries the saturation table verbatim",
      fw.to_markdown_saturation(_eff) in _readme)

# --- every image in this README has to have a command that writes it
_builders = {
    "autotune.png": "tools/make_figures.py",
    "bandwidth_sweep.png": "tools/make_figures.py",
    "current_loop.png": "tools/make_figures.py",
    "fieldweakening.png": "tools/make_figures.py",
    "sensing.png": "tools/make_figures.py",
    "speed_loop.png": "tools/make_figures.py",
    "windup.png": "tools/make_figures.py",
    "demo_screenshot.png": "tools/make_screenshot.py",
}
_block = _readme.split("## Reproduce it", 1)[1].split("```", 2)[1]
_shown = sorted(set(re.findall(r'src="((?:results|docs)/[^"]+)"', _readme)))
check("every image in this README is written by a command the reproduce block runs",
      bool(_shown) and all(
          (os.path.exists(os.path.join(_root, _rel))
           and (_rel.startswith("docs/")
                or (_builders.get(os.path.basename(_rel), "<none>") in _block)))
          for _rel in _shown),
      ", ".join(_rel for _rel in _shown
                if not (os.path.exists(os.path.join(_root, _rel))
                        and (_rel.startswith("docs/")
                             or (_builders.get(os.path.basename(_rel), "<none>") in _block))))
      or "%d images, all accounted for" % len(_shown))
check("and no image is committed without one",
      all(_n in _builders and _builders[_n] in _block
          for _n in os.listdir(os.path.join(_root, "results"))
          if _n.endswith((".png", ".gif"))),
      ", ".join(_n for _n in os.listdir(os.path.join(_root, "results"))
                if _n.endswith((".png", ".gif"))
                and not (_n in _builders and _builders[_n] in _block)))

# what the assumed noise level costs: the sweep table in the README is the command's own output, and
# the two claims the section makes about it are checked here rather than asserted
_ns = sensing.noise_sweep(motor_mod.get("2207-drone"), 700.0)
_ns_md = sensing.noise_sweep_markdown(_ns, "2207-drone")
check("the README carries the noise sweep table verbatim", _ns_md in _readme,
      "table missing from README" if _ns_md not in _readme else "")
check("the filter ranking does not depend on the assumed noise level",
      len({tuple(r["order"]) for r in _ns["rows"]}) == 1,
      "orders: %r" % [r["order"] for r in _ns["rows"]])
_ratios = {round(r["cells"][0]["ripple_a"] / r["noise_a"], 2) for r in _ns["rows"]}
check("each noise level is an independent draw, so the ratio is not exactly constant",
      len(_ratios) > 1, "ratios: %r" % sorted(_ratios))
_ns6 = sensing.noise_sweep(motor_mod.get("2207-drone"), 700.0, t_end=0.006)
check("at the 6 ms window the section uses, the filter order is not resolved",
      len({tuple(r["order"]) for r in _ns6["rows"]}) > 1,
      "orders: %r" % [r["order"] for r in _ns6["rows"]])

# the gain schedule: the README block is the command's own output, and the two claims it makes are
# checked here rather than asserted
_ad = adapt.sweep(motor_mod.get("servo-small"), 700.0)
_ad_md = adapt.to_markdown(_ad, "servo-small")
check("the README carries the gain-schedule table verbatim", _ad_md in _readme,
      "table missing from README" if _ad_md not in _readme else "")
check("a schedule never asks for more bandwidth than the design",
      all(r["fits_hz"] <= 700.0 for r in _ad["rows"]), [r["fits_hz"] for r in _ad["rows"]])
_six = [r for r in _ad["rows"] if r["vmax"] == 6.0][0]
check("at the sagged bus the scheduled loop is not faster than the over-driven one",
      _six["rows"]["scheduled"]["rise_s"] >= _six["rows"]["fixed"]["rise_s"],
      (_six["rows"]["scheduled"]["rise_s"], _six["rows"]["fixed"]["rise_s"]))

# the hot winding: the README block is the command's own output, and the prediction it rests on is
# checked against the simulation rather than asserted
# the README's run is at 2000 rpm, where the magnet side is visible: at standstill ke*wm is zero and
# the weaker magnets change nothing at all
_HOT_WM = 2000 * 2 * 3.141592653589793 / 60.0
_hot = adapt.hot_sweep(motor_mod.get("servo-small"), bandwidth_hz=700.0, wm=_HOT_WM)
_hot_md = adapt.hot_markdown(_hot, "servo-small")
check("the README carries the hot-winding table verbatim", _hot_md in _readme,
      "table missing from README" if _hot_md not in _readme else "")
check("a hotter winding asks for more volts and a larger integral",
      _hot["rows"][-1]["v_required"] > _hot["rows"][0]["v_required"]
      and _hot["rows"][-1]["ki_ratio"] > 1.0,
      (_hot["rows"][-1]["v_required"], _hot["rows"][-1]["ki_ratio"]))
# at 80 C, because at 120 C and 2000 rpm neither design reaches 90% inside the window and the rise
# time is None on both - which is itself the finding the prose reports
check("the cold design is slower on the hot winding than the one redesigned there",
      _hot["rows"][1]["rows"]["cold"]["rise_s"] > _hot["rows"][1]["rows"]["hot"]["rise_s"],
      (_hot["rows"][1]["rows"]["cold"]["rise_s"], _hot["rows"][1]["rows"]["hot"]["rise_s"]))

# the magnet side of the heat: the two effects pull opposite ways, and that is measurable rather than
# asserted, so the claim in the prose is checked here
_hot_spin = adapt.hot_sweep(motor_mod.get("servo-small"), bandwidth_hz=700.0,
                            wm=2000 * 2 * 3.141592653589793 / 60.0)
_hot_r_only = adapt.hot_sweep(motor_mod.get("servo-small"), bandwidth_hz=700.0,
                              wm=2000 * 2 * 3.141592653589793 / 60.0, ke_alpha=0.0)
check("a weaker magnet asks for fewer volts than a resistance-only model at the same heat",
      _hot_spin["rows"][-1]["v_required"] < _hot_r_only["rows"][-1]["v_required"],
      (_hot_spin["rows"][-1]["v_required"], _hot_r_only["rows"][-1]["v_required"]))
check("and the magnet side is worth more than the resistance costs at 80 C",
      _hot_spin["rows"][1]["rows"]["cold"]["rise_s"]
      < _hot_r_only["rows"][1]["rows"]["cold"]["rise_s"],
      (_hot_spin["rows"][1]["rows"]["cold"]["rise_s"],
       _hot_r_only["rows"][1]["rows"]["cold"]["rise_s"]))

check("heat takes the bandwidth the bus can fund, and at 80 C there is none left",
      _hot["rows"][0]["funded_hz"] > 0.0 and _hot["rows"][1]["funded_hz"] == 0.0,
      [r["funded_hz"] for r in _hot["rows"]])

# the reproduce block states how many checks there are, and a hand-written count drifts (armlab and
# what a controller does with the field-weakening ceiling: the solver's point, handed to a PI
_hold = fw.sim_hold(motor_mod.get("5065-hub"), iq_a=5.0)
check("a controller holds the solver's field-weakening ceiling, once the d integrator is free",
      _hold["base_hz"] < _hold["solver_top_hz"] <= _hold["simulated_top_hz"] * 1.01,
      (round(_hold["base_hz"]), round(_hold["simulated_top_hz"]), round(_hold["solver_top_hz"])))
_circ = fw.sim_hold(motor_mod.get("5065-hub"), iq_a=5.0)["rows"]
check("the field-weakening ceiling is where the bus and the current circle run out together",
      all(r["current_circle"] for r in _circ) and abs(_circ[-1]["current_a"] - 10.0) < 0.05,
      [round(r["current_a"], 2) for r in _circ])
_settle = [r["settle_s"] for r in fw.sim_hold(motor_mod.get("5065-hub"), iq_a=5.0)["rows"]]
check("the loop reaches every field-weakening point inside the run, and the last one takes longest",
      all(0.0 < x < 0.01 for x in _settle) and _settle[-1] > _settle[0],
      [round(1e3 * x, 1) for x in _settle])
check("the trap the anti-windup caused is gone: the d axis reaches the id that unloads the q axis",
      abs(fw.sim_hold(motor_mod.get("5065-hub"), iq_a=5.0, fractions=(0.8,))["rows"][0]["id_error_a"]) < 0.05)
check("the id a drive needs is nothing below base speed and negative above it",
      fw.id_that_fits(motor_mod.get("5065-hub"), 5.0, 2 * math.pi * _hold["base_hz"] * 0.8) == 0.0
      and fw.id_that_fits(motor_mod.get("5065-hub"), 5.0,
                          2 * math.pi * _hold["solver_top_hz"]) < -1.0)
check("decoupled cancels both cross terms, so the q axis tracks a d-axis reference at speed",
      abs(coupling.simulate(motor_mod.get("5065-hub"), 1000.0, iq_ref=5.0, we_hz=1400.0, t_end=0.02,
                            decoupled=True, id_ref_a=-4.0, vector_limit=True)["iq_error"]) < 0.02
      and abs(coupling.simulate(motor_mod.get("5065-hub"), 1000.0, iq_ref=5.0, we_hz=1400.0,
                                t_end=0.02, decoupled=False, id_ref_a=-4.0,
                                vector_limit=True)["iq_error"]) > 0.5)
_fw_out = __import__("subprocess").run(
    [sys.executable, "-m", "focsim", "fieldweakening", "--motor", "5065-hub", "--sim-hold"],
    cwd=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    capture_output=True, text=True, check=True).stdout.rstrip("\n")
check("the README's sim-hold block is the command's own output", _fw_out in _readme)

# drivelab both shipped a stale one), so the file counts its own check() calls and holds the README to
# it. This check is one of them, so the total is the count so far plus this one.
# The Limits sections in this series have twice gone stale - a section lands and the prose that says
# the thing is missing stays - so the two claims most likely to rot are checked here.
_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_text = open(os.path.join(_root, "README.md")).read()
_limits_start = _text.index("## Limits")
_limits_end = _text.find("\n## ", _limits_start + 3)
_limits = _text[_limits_start:] if _limits_end < 0 else _text[_limits_start:_limits_end]

check("the Limits no longer claim the hot-winding half is unpriced",
      "`bus` prices the first half." not in " ".join(_limits.split())
      and "adapt --hot" in _limits, _limits[:120])

_cli_src = open(os.path.join(_root, "focsim", "__main__.py")).read()
_named = sorted(set(re.findall(r"--[a-z0-9][a-z0-9-]+", _limits)))
_missing = [f for f in _named if f not in _cli_src]
check("every flag the Limits name exists in the CLI", bool(_named) and not _missing,
      "missing: %s" % _missing)

# 40. the winding thermal model: copper's coefficient, the fixed point, the time, and the README
_servo = motor_mod.get("servo-small")
_hub = motor_mod.get("5065-hub")
check("the winding's resistance rises at copper's coefficient",
      abs(winding.r_at(_servo, 130.0) / _servo["R"] - 1.43) < 0.005,
      winding.r_at(_servo, 130.0) / _servo["R"])
_fixed = winding.steady_state_c(_hub, 30.0)
check("the steady state is a fixed point of the loss balance",
      abs(_fixed - (25.0 + _hub["rth_k_per_w"] * winding.copper_loss_w(_hub, 30.0, _fixed))) < 1e-6,
      _fixed)
check("a current whose steady state is under the limit has no time to it",
      winding.time_to_c(_hub, 30.0, 130.0) is None and _fixed < 130.0, _fixed)
_t = winding.time_to_c(_servo, 5.0, 130.0)
check("the time to the limit lands where the ODE crosses it",
      _t is not None and 150.0 < _t < 200.0, _t)
check("the servo cannot hold 5 A but the hub can hold 30 A",
      winding.time_to_c(_servo, 5.0, 130.0) is not None
      and winding.time_to_c(_hub, 30.0, 130.0) is None)
_rows = winding.duty(_servo, (5.0,), 130.0)["rows"][0]
check("at the limit the servo's design is no longer funded",
      _rows["voltage_bound_at_limit"] is False and _rows["design_funded"] is False,
      (_rows["v_steady_at_limit"], _rows["funded_hz_at_limit"]))
for _name in ("servo-small", "2207-drone", "5065-hub"):
    _rep = winding.duty(motor_mod.get(_name), (2.0, 5.0, 10.0, 20.0, 30.0), 130.0)
    _rows_md = ["| %s %s" % (_name, r) for r in winding.to_markdown(_rep, _name).split("\n")[2:]]
    check("the README quotes the winding table for %s" % _name,
          all(r in _readme for r in _rows_md), [r for r in _rows_md if r not in _readme])

# 41. the encoder's own resolution, against a Monte Carlo of the same estimator
_enc = motor_mod.get("servo-small")
check("the speed floor falls as the square root of the difference window",
      abs(encoder.speed_noise_rad_s(4096, 0.001, 16) * 4.0
          - encoder.speed_noise_rad_s(4096, 0.001, 1)) < 1e-12)
check("and it halves when the counts per revolution double",
      abs(encoder.speed_noise_rad_s(8192, 0.001) * 2.0
          - encoder.speed_noise_rad_s(4096, 0.001)) < 1e-12)
_mc = encoder.simulate_noise(4096, 0.001, 100.0)
_an = encoder.speed_noise_rad_s(4096, 0.001)
check("the formula agrees with a Monte Carlo of the same estimator to within 5 percent",
      abs(_mc - _an) / _an < 0.05, (_an, _mc))
_rows_e = encoder.table(_enc)
check("a 100 Hz speed loop would turn the estimate's floor into more than the rated torque",
      _rows_e[0]["ripple_ratio"] > 1.0 and _rows_e[-1]["ripple_ratio"] < 1.0,
      [(r["counts_per_rev"], round(r["ripple_ratio"], 1)) for r in _rows_e])
check("the README quotes the encoder table",
      all(("| %d counts/rev | %.0f ms | %.2f rad/s |" % (r["counts_per_rev"],
                                                        1000.0 * r["period_s"], r["sigma_w"]))
          in _readme for r in _rows_e),
      [(r["counts_per_rev"], r["period_s"]) for r in _rows_e])

# 41b. interpolation: the quantisation moved onto the clock, and what that trades
_interp = encoder.interpolation_rows()
check("the interpolated floor is the differenced one with the sample period swapped for the clock, "
      "and it carries the square of the speed",
      abs(encoder.interpolated_noise_rad_s(4096, 100.0)
          / encoder.interpolated_noise_rad_s(4096, 50.0) - 4.0) < 1e-9)
_mc_i = encoder.simulate_interpolated_noise(4096, 100.0)
_an_i = encoder.interpolated_noise_rad_s(4096, 100.0)
check("the interpolated formula agrees with a Monte Carlo of two rounded timestamps to 5 percent",
      abs(_mc_i - _an_i) / _an_i < 0.05, (_an_i, _mc_i))
_cross = math.sqrt(encoder.CLOCK_HZ / encoder.PERIODS[0]) * 2.0 * math.pi / 4096
check("the two floors cross where one count is one sample period's worth of clock ticks",
      abs(_cross - 343.0) < 1.0
      and abs(encoder.interpolated_noise_rad_s(4096, _cross)
              / encoder.speed_noise_rad_s(4096, encoder.PERIODS[0]) - 1.0) < 1e-6, _cross)
_rows_i = _interp["rows"]
check("interpolation wins below that speed and loses above it, in the same table",
      _rows_i[0]["interpolated_noise"] < _rows_i[0]["difference_noise"][0] / 1000.0
      and _rows_i[-1]["interpolated_noise"] > 5.0 * _rows_i[-1]["difference_noise"][0],
      (_rows_i[0]["interpolated_noise"], _rows_i[-1]["interpolated_noise"]))
check("and its update rate is the edge rate, which falls with the speed",
      abs(_rows_i[1]["edge_rate_hz"] / _rows_i[0]["edge_rate_hz"] - 10.0) < 1e-9
      and _rows_i[0]["edge_rate_hz"] > 100.0 > 0.1 * _rows_i[0]["edge_rate_hz"])
check("the README quotes the interpolation table",
      all(line in _readme for line in encoder.interpolation_markdown(_interp).splitlines()
          if line.startswith("|")),
      [line for line in encoder.interpolation_markdown(_interp).splitlines()
       if line.startswith("|") and line not in _readme])

# 42. the sampled-data margin: it approaches the continuous one as the switching ratio rises
_samp = loops.sampled_margins(motor_mod.get("servo-small"), 100.0)
check("the sampled margin rises with the switching ratio towards the continuous one",
      _samp["rows"][0]["phase_margin_deg"] < _samp["rows"][1]["phase_margin_deg"]
      < _samp["rows"][-1]["phase_margin_deg"] < _samp["continuous_pm_deg"] + 1.0,
      [r["phase_margin_deg"] for r in _samp["rows"]])
_fast = loops.sampled_margins(motor_mod.get("servo-small"), 200.0)
check("a design clocked below ten times its bandwidth has no margin, and the simulation agrees",
      _fast["rows"][0]["stable"] is False
      and loops.sampled_margins(motor_mod.get("servo-small"), 200.0)["rows"][-1]["stable"] is True,
      [(r["fsw_hz"], r["stable"]) for r in _fast["rows"]])
check("the README quotes the sampled margin tables",
      all(("| %.0f Hz (continuous" % bw) in _readme for bw in (100.0, 200.0, 700.0)))

# 45. switch resistance: nothing while there are volts, the closed form at the rail
_rds = switching.rds_case(motor_mod.get("servo-small"))
check("switch resistance costs nothing until the rail is reached",
      abs(_rds["rows"][1]["shortfall_ma"] - _rds["rows"][1]["predicted_shortfall_ma"]) < 20.0,
      [(round(r["shortfall_ma"], 1), round(r["predicted_shortfall_ma"], 1)) for r in _rds["rows"]])
check("and the shortfall grows with the device, in the closed form's proportion",
      _rds["rows"][2]["shortfall_ma"] > 2.0 * _rds["rows"][1]["shortfall_ma"],
      [round(r["shortfall_ma"], 1) for r in _rds["rows"]])
check("the README quotes the switch-resistance table",
      "| switch resistance | settled current |" in _readme)

# 48. holding a field-weakening point: the rail stops it before the winding does
_hold = winding.field_weakening_hold(motor_mod.get("servo-small"))
check("the hold time falls as the d-axis current grows, and the rail ends it",
      _hold["rows"][0]["hold_s"] > _hold["rows"][3]["hold_s"] > 0
      and _hold["rows"][4]["fits"] is False
      and _hold["rows"][4]["bound_by"] == "the rail",
      [(r["we_hz"], r["hold_s"], r["fits"]) for r in _hold["rows"]])
check("and the rating itself is short-term on this motor",
      winding.current_for_c(motor_mod.get("servo-small")) < 4.5,
      winding.current_for_c(motor_mod.get("servo-small")))
check("the README quotes the field-weakening hold table",
      "| electrical speed | id | total current |" in _readme)

# 51. an observer beats a difference on noise, and has a bandwidth edge
_obs = encoder.observer_sweep()
check("the observer is quieter than a difference up to 100 Hz and noisier by 200",
      all(r["noise_rad_s"] < r["difference_noise_rad_s"] for r in _obs["rows"][:3])
      and _obs["rows"][3]["noise_rad_s"] > _obs["rows"][3]["difference_noise_rad_s"],
      [(r["bandwidth_hz"], round(r["noise_rad_s"], 3)) for r in _obs["rows"]])
check("and its noise rises with the bandwidth, which is the trade it offers",
      all(a["noise_rad_s"] < b["noise_rad_s"] for a, b in zip(_obs["rows"], _obs["rows"][1:])),
      [round(r["noise_rad_s"], 3) for r in _obs["rows"]])
check("the README quotes the observer table", "| observer bandwidth | speed noise |" in _readme)

# 52. what the bridge loses, and where switching overtakes conduction
from focsim import losses as _losses
_mo = motor_mod.get("5065-hub")
check("conduction is exactly three rds i^2, one device per phase",
      abs(_losses.conduction_loss(5.0, 0.020) - 3 * 0.020 * 25.0) < 1e-12)
check("switching loss is linear in frequency, in volts and in current",
      abs(_losses.switching_loss(20000.0, 48.0, 7.0) - 2 * _losses.switching_loss(10000.0, 48.0, 7.0)) < 1e-12
      and abs(_losses.switching_loss(20000.0, 96.0, 7.0) - 2 * _losses.switching_loss(20000.0, 48.0, 7.0)) < 1e-12)
check("no current means no loss of either kind",
      _losses.conduction_loss(0.0) == 0.0 and _losses.switching_loss(20000.0, 48.0, 0.0) == 0.0)
_d = _losses.drive(_mo, 5.0, 20000.0, 0.5e-6)
check("the drive's energy balance closes: in equals out plus every loss",
      abs(_d["p_in_w"] - (_d["p_out_w"] + _d["p_copper_w"] + _d["p_inverter_w"])) < 1e-9)
_f = _losses.crossover_fsw(_mo, 5.0)
_var_at_f = _losses.ripple_variance_a2(_mo, 5.0, _f)
_bt = _losses.bridge_thermal(_mo, 5.0, 20000.0, 0.5e-6)
check("the bridge's junction temperature is a fixed point of its own loss",
      all(abs(r["junction_c"] - (25.0 + r["rth_k_per_w"] * r["inverter_w"])) < 1e-6 for r in _bt),
      [(r["rth_k_per_w"], r["junction_c"]) for r in _bt])
check("and it settles well below the 125 C bound, even through a poor path",
      _bt[-1]["rth_k_per_w"] == 10.0 and _bt[-1]["junction_c"] < 60.0
      and _bt[0]["junction_c"] < _bt[-1]["junction_c"], _bt[-1]["junction_c"])

check("the crossing is where the two losses are equal, ripple included, and conduction wins below it",
      abs(_losses.conduction_loss(5.0, ripple_var_a2=_var_at_f)
          - _losses.switching_loss(_f, _mo["vdc_v"], 5.0 * math.sqrt(2))) < 1e-6)
_cross = _losses.crossover_sweep(_mo)
check("the crossing rises with current above 1 A and flattens where the ripple dominates",
      all(a["crossover_hz"] < b["crossover_hz"] for a, b in zip(_cross[1:], _cross[2:]))
      and abs(_cross[0]["crossover_hz"] / _cross[1]["crossover_hz"] - 1.0) < 0.05
      and not _cross[0]["switching_dominates"] and not _cross[-1]["switching_dominates"],
      [(r["i_rms"], round(r["crossover_hz"])) for r in _cross])
# the ripple: a triangle's variance is delta^2/12, and the duty integral has a closed form at zero
# back-EMF, which is what makes this a model rather than a fudge factor
_tri = [abs(((k % 100) / 50.0) - 1.0) for k in range(10000)]   # a triangle of peak-to-peak 1
_tri_mean = sum(_tri) / len(_tri)
_tri_var = sum((x - _tri_mean) ** 2 for x in _tri) / len(_tri)
check("a triangular ripple has variance delta^2/12 about its mean",
      abs(_tri_var - 1.0 / 12.0) < 1e-4, (_tri_var, 1.0 / 12.0))
check("at zero back-EMF the duty is 0.5 everywhere and the variance is the closed form",
      abs(_losses.ripple_variance_a2(_mo, 5.0, 20000.0, modulation=0.0)
          - (_mo["vdc_v"] / (4 * _mo["L"] * 20000.0)) ** 2 / 12.0) < 1e-12)
check("the ripple variance falls as the square of the switching frequency",
      abs(_losses.ripple_variance_a2(_mo, 5.0, 40000.0)
          - 0.25 * _losses.ripple_variance_a2(_mo, 5.0, 20000.0)) < 1e-12)
check("the ripple raises the light-load crossing and barely touches the rated one",
      _losses.crossover_fsw(_mo, 1.0) > 1.4 * _losses.crossover_fsw(_mo, 1.0, ripple=False)
      and abs(_losses.crossover_fsw(_mo, 5.0) / _losses.crossover_fsw(_mo, 5.0, ripple=False) - 1.0) < 0.02,
      (_losses.crossover_fsw(_mo, 1.0), _losses.crossover_fsw(_mo, 1.0, ripple=False)))
check("the conduction loss the ripple adds is what the README says it is",
      "%.3f A^2" % _losses.ripple_variance_a2(_mo, 5.0, 20000.0) in _readme
      and "+80%% at 1 A" % () in _readme
      and "%.0f kHz to %.0f kHz" % (_losses.crossover_fsw(_mo, 1.0, ripple=False) / 1000.0,
                                    _losses.crossover_fsw(_mo, 1.0) / 1000.0) in _readme,
      _losses.ripple_variance_a2(_mo, 5.0, 20000.0))
_lrep = _losses.report("5065-hub", 5.0)
check("the README quotes the loss tables it measured",
      _losses.to_markdown(_lrep["rows"]) in _readme
      and _losses.crossover_markdown(_lrep["current_sweep"]) in _readme)
check("the README states the crossing and the bridge loss it measured",
      "%.2f W" % next(r for r in _lrep["rows"] if r["fsw_hz"] == 20000.0)["p_inverter_w"] in _readme
      and "%.0f kHz at 5 A rms" % (_lrep["crossover_hz"] / 1000.0) in _readme)

# the device at its own temperature: the on-resistance up, the diode drop down, the switching term
# untouched, and the crossing moving with the resistance because it is a ratio of the two losses
check("the on-resistance rises 0.4%/K from 25 C and the diode drop falls 2 mV/K",
      abs(_losses.rds_at(0.020, 125.0) - 0.028) < 1e-12
      and abs(_losses.vf_at(0.7, 125.0) - 0.5) < 1e-12
      and abs(_losses.rds_at(0.020, 25.0) - 0.020) < 1e-15)
_hot = _losses.drive(_mo, 5.0, 20000.0, 0.5e-6, t_junction_c=125.0)
_cold = _losses.drive(_mo, 5.0, 20000.0, 0.5e-6, t_junction_c=25.0)
check("a hot bridge loses more to conduction, less to the diode, and the same to switching",
      _hot["p_conduction_w"] > _cold["p_conduction_w"]
      and _hot["p_diode_w"] < _cold["p_diode_w"]
      and abs(_hot["p_switching_w"] - _cold["p_switching_w"]) < 1e-12, (_hot, _cold))
check("the bridge loss rises 24% from 25 C to 125 C at 5 A rms",
      abs(_hot["p_inverter_w"] / _cold["p_inverter_w"] - 1.24) < 0.01,
      (_hot["p_inverter_w"], _cold["p_inverter_w"]))
check("the crossing scales with the on-resistance, which is what it is a ratio of",
      abs(_losses.crossover_fsw(_mo, 5.0, t_junction_c=125.0)
          / _losses.crossover_fsw(_mo, 5.0, t_junction_c=25.0) - 1.4) < 0.02,
      (_losses.crossover_fsw(_mo, 5.0, t_junction_c=125.0),
       _losses.crossover_fsw(_mo, 5.0, t_junction_c=25.0)))
_tt = _losses.temperature_sweep(_mo)
_bad_t = [line for line in _losses.temperature_markdown(_tt).splitlines()
          if " ".join(line.split()) not in " ".join(readme.split())]
check("the README quotes the temperature table it measured", not _bad_t, _bad_t)

# the switching term's temperature coefficient, swept: what the omission was worth
_tc = _losses.bridge_thermal_tempco_sweep(_mo, 5.0, 20000.0, 0.5e-6)
check("the switching tempco sweep is four coefficients on two thermal paths", len(_tc) == 8)
_by = {(round(r["tempco_per_k"], 4), r["rth_k_per_w"]): r for r in _tc}
check("more temperature coefficient settles hotter, monotonically",
      all(_by[(b, 10.0)]["junction_c"] > _by[(a, 10.0)]["junction_c"]
          for a, b in zip(_losses.E_SW_TEMPCO_SWEEP, _losses.E_SW_TEMPCO_SWEEP[1:])))
check("and the whole effect at 5 A is under a kelvin even at 0.5%/K",
      _by[(0.005, 10.0)]["junction_c"] - _by[(0.0, 10.0)]["junction_c"] < 1.0,
      (_by[(0.005, 10.0)]["junction_c"], _by[(0.0, 10.0)]["junction_c"]))
check("zero coefficient reproduces the shipped bridge thermal table",
      abs(_by[(0.0, 10.0)]["junction_c"] - _bt[3]["junction_c"]) < 1e-9
      and abs(_by[(0.0, 1.0)]["junction_c"] - _bt[0]["junction_c"]) < 1e-9,
      (_by[(0.0, 10.0)], _bt[3]))
_readme_tc = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "README.md")).read()
check("the README quotes the whole switching tempco table",
      all(line in _readme_tc for line in
          _losses.bridge_thermal_tempco_markdown(_tc).splitlines()))

# --- reverse recovery, and the dead time that creates it ------------------------

check("no dead time, no body-diode conduction, no recovery",
      _losses.reverse_recovery_loss(5.0, 20000.0, 0.0, 48.0) == 0.0)
check("a dead interval creates one",
      _losses.reverse_recovery_loss(5.0, 20000.0, 0.5e-6, 48.0) > 0.0)

_rr_short = _losses.reverse_recovery_loss(5.0, 20000.0, 0.5e-6, 48.0)
_rr_long = _losses.reverse_recovery_loss(5.0, 20000.0, 2.0e-6, 48.0)
check("the charge saturates: 2 us of dead time stores no more than 0.5 us",
      abs(_rr_long - _rr_short) / _rr_short < 0.01, "%.6g vs %.6g" % (_rr_short, _rr_long))
check("the diode drop does not saturate: 2 us costs 4x 0.5 us",
      abs(_losses.diode_loss(5.0, 20000.0, 2.0e-6)
          - 4.0 * _losses.diode_loss(5.0, 20000.0, 0.5e-6)) < 1e-12)

_rr_20 = _losses.reverse_recovery_loss(5.0, 20000.0, 1e-6, 48.0)
check("recovery is linear in frequency",
      abs(_losses.reverse_recovery_loss(5.0, 40000.0, 1e-6, 48.0) - 2.0 * _rr_20) < 1e-12)
check("recovery is linear in bus voltage",
      abs(_losses.reverse_recovery_loss(5.0, 20000.0, 1e-6, 96.0) - 2.0 * _rr_20) < 1e-12)

_d_plain = _losses.drive(_mo, 5.0, 20000.0, 0.5e-6)
_d_rr = _losses.drive(_mo, 5.0, 20000.0, 0.5e-6, q_rr_ref_c=_losses.Q_RR_REF_C)
check("the default loss tables are the no-recovery case", _d_plain["p_recovery_w"] == 0.0)
check("asking for it adds a positive term to the bridge",
      _d_rr["p_recovery_w"] > 0.0 and _d_rr["p_inverter_w"] > _d_plain["p_inverter_w"],
      "%.3f W" % _d_rr["p_recovery_w"])

_rr_rows = [line for line in _losses.rr_markdown(
    _losses.rr_sweep(_mo)).splitlines() if line.startswith("|")]
check("the recovery table has 15 data rows and two headers", len(_rr_rows) == 17, str(len(_rr_rows)))
for _line in _rr_rows:
    check("the recovery table row is in the README", _line in _readme, _line)

# --- a hot winding, and the speed range it costs ---------------------------------------

_coupling = coupling
_hot = _coupling.hot_winding_case()
check("resistance rises 0.393%/K from 20 C",
      abs(_coupling.resistance_at(0.1, 120.0) - 0.1 * (1.0 + 0.00393 * 100.0)) < 1e-12)
check("a hot winding lowers the frequency the bus can hold, on every motor",
      all(all(b["max_electrical_hz"] < a["max_electrical_hz"]
              for a, b in zip([r for r in _hot if r["motor"] == m],
                              [r for r in _hot if r["motor"] == m][1:]))
          for m in {r["motor"] for r in _hot}), _hot[:2])
_by_motor = {}
for _r in _hot:
    _by_motor.setdefault(_r["motor"], []).append(_r)
check("every motor loses speed range monotonically with temperature",
      all(all(b["lost_pct"] > a["lost_pct"] for a, b in zip(v, v[1:])) for v in _by_motor.values()),
      _by_motor)
check("the loss is a few percent and not nothing",
      1.0 < max(r["lost_pct"] for r in _hot) < 10.0, max(r["lost_pct"] for r in _hot))
for _line in _coupling.hot_winding_markdown(_hot).splitlines():
    if _line.startswith("|"):
        check("the hot-winding table row is in the README", _line in _readme, _line)




# --- the winding temperature from the drive's own voltage and current
from focsim import thermal_estimate as _te
_m5065 = motor_mod.get("5065-hub")
_clean = _te.estimate_table(_m5065)
check("with nothing unmodelled the estimate is the winding's own temperature",
      all(abs(r["error_k"]) < 0.1 for r in _clean["rows"]),
      [round(r["error_k"], 2) for r in _clean["rows"]])
check("a series resistance the drive does not model reads as a hotter winding",
      all(20.0 < r["error_k"] < 30.0 for r in _te.estimate_table(_m5065, bridge_ohm=0.005)["rows"]),
      [round(r["error_k"], 1) for r in _te.estimate_table(_m5065, bridge_ohm=0.005)["rows"]])
_noise = _te.noise_table(_m5065)
check("more shunt noise spreads the estimate and never sharpens it",
      all(a["spread_k"] < b["spread_k"] for a, b in zip(_noise["rows"], _noise["rows"][1:])),
      [(r["noise_a"], round(r["spread_k"], 2)) for r in _noise["rows"]])
_foc_readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                "README.md")).read()
for _line in _te.estimate_markdown(_clean).splitlines():
    check("the README quotes the clean estimate table", _line in _foc_readme, _line)
for _line in _te.estimate_markdown(_te.estimate_table(_m5065, bridge_ohm=0.005)).splitlines():
    check("the README quotes the bridge-resistance table", _line in _foc_readme, _line)
for _line in _te.noise_markdown(_noise).splitlines():
    check("the README quotes the noise table", _line in _foc_readme, _line)


# the switching term at the ripple peaks, which is what a commutation actually carries
from focsim import losses as _lo
_sw_rip = _lo.switching_ripple_sweep(_m5065)
_by_i = {r["i_rms"]: r for r in _sw_rip}
check("the mean-current switching term understates the ripple-peak one by several times at light load",
      _by_i[0.2]["ratio"] > 5.0 and _by_i[0.5]["ratio"] > 2.5, [(r["i_rms"], r["ratio"]) for r in _sw_rip])
check("and the two agree once the load is large against its own ripple, which is the control",
      abs(_by_i[5.0]["ratio"] - 1.0) < 0.10, _by_i[5.0]["ratio"])
check("the commutation current at 0.2 A is the ripple, not the fundamental",
      _by_i[0.2]["i_avg_a"] > 5.0 * _by_i[0.2]["i_avg_fundamental_a"],
      (_by_i[0.2]["i_avg_a"], _by_i[0.2]["i_avg_fundamental_a"]))
check("and the verdict flips: switching dominates at light load once the peaks are charged",
      not _by_i[0.2]["switching_dominates_mean"] and _by_i[0.2]["switching_dominates_ripple"],
      _by_i[0.2])
check("the crossing at 0.2 A more than halves when the ripple peaks are charged",
      _by_i[0.2]["crossover_ripple_hz"] < 0.5 * _by_i[0.2]["crossover_hz"],
      (_by_i[0.2]["crossover_hz"], _by_i[0.2]["crossover_ripple_hz"]))
for _line in _lo.switching_ripple_markdown(_sw_rip).splitlines():
    check("the README quotes the ripple-peak switching table", _line in _foc_readme, _line)

# ---- the driver's current, the other way to set an edge --------------------------------------
_gc = _losses.gate_current_rows()
_gl = _losses.gate_load_rows()
check("a drive current is a resistor of (Vgs - Vplateau)/I, so the two models agree when lined up",
      abs(_gc[2]["rg_equivalent_ohm"] - (10.0 - _gl[2]["plateau_v"]) / 0.5) < 1e-9,
      _gc[2]["rg_equivalent_ohm"])
check("a current-limited edge is Qgd/I and does not move with the load, while the resistor's does",
      abs(_gl[0]["edge_current_s"] - _gl[-1]["edge_current_s"]) < 1e-15
      and _gl[-1]["edge_resistor_s"] > 1.4 * _gl[0]["edge_resistor_s"],
      [(r["edge_resistor_s"], r["edge_current_s"]) for r in _gl])
check("the plateau is Vth + I/gm, which is why the resistor's edge time rises",
      abs(_gl[3]["plateau_v"] - (3.0 + 20.0 / 8.0)) < 1e-12, _gl[3]["plateau_v"])
check("the README quotes the driver-current tables",
      all(line in open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                    "README.md")).read()
          for line in _losses.gate_current_markdown(_gc, _gl).splitlines() if line.startswith("|")))

# the count guard belongs at the end: where it sat, it compared the README with the checks that ran
# before it, so every check added after it - including this section's - was invisible to it and the
# stated count had drifted from 298 to 310.

# --- the switches' output capacitance: the loss with no current in it ------------------------
_coss = _lo.coss_sweep(motor_mod.get("5065-hub"))
_coss_20k = [r for r in _coss if r["fsw_hz"] == 20000.0 and r["c_oss_f"] == 1.0e-9]
check("the capacitance loss is 3 C vdc^2 f, with no current anywhere in it",
      abs(_lo.coss_loss(20000.0, 16.0, 1.0e-9) - 3.0 * 1.0e-9 * 16.0 ** 2 * 20000.0) < 1e-15,
      _lo.coss_loss(20000.0, 16.0, 1.0e-9))
check("it does not move with the load, which is the whole point",
      len({round(r["p_coss_w"], 12) for r in _coss if r["fsw_hz"] == 20000.0
           and r["c_oss_f"] == 1.0e-9}) == 1)
check("its share of the bridge falls as the current rises: 64% at 0.2 A against 5.8% at 5 A",
      abs(_coss_20k[0]["share_pct"] - 64.0) < 1.0 and abs(_coss_20k[-1]["share_pct"] - 5.8) < 0.5,
      [r["share_pct"] for r in _coss_20k])
check("and it goes as the frequency, so 100 kHz is five times the 20 kHz loss",
      abs(_lo.coss_loss(100000.0, 16.0, 1.0e-9) / _lo.coss_loss(20000.0, 16.0, 1.0e-9) - 5.0) < 1e-12)
for _line in _lo.coss_markdown(_coss).splitlines():
    if _line.startswith("|"):
        check("the README quotes the capacitance table", _line in _readme, _line)

# --- the gate resistor, which is where the switching loss comes from --------------------------
_gd = _lo.gate_drive_sweep(motor_mod.get("5065-hub"), 5.0, 20000.0)
check("the gate resistor that reproduces the reference device gives its own switching energy back",
      abs(_lo.switching_energy_from_edge(400.0, 10.0, _lo.edge_time_s(_lo.RG_REF_OHM))
          - _lo.E_SW_REF_J) < 1e-12,
      _lo.switching_energy_from_edge(400.0, 10.0, _lo.edge_time_s(_lo.RG_REF_OHM)))
check("the edge time is linear in the gate resistor and the switching loss is linear in the edge",
      all(abs(r["edge_s"] / r["rg_ohm"] - _gd[0]["edge_s"] / _gd[0]["rg_ohm"]) < 1e-18 for r in _gd)
      and all(abs(r["p_switch_w"] / r["edge_s"]
                  / (_gd[0]["p_switch_w"] / _gd[0]["edge_s"]) - 1.0) < 1e-12 for r in _gd))
check("the gate drive's own loss is 6 Qg Vgs f and does not care about the load or the bus",
      all(abs(r["p_gate_w"] - 6.0 * 20e-9 * 10.0 * 20000.0) < 1e-15 for r in _gd)
      and abs(_lo.gate_charge_loss(20000.0) - _lo.gate_charge_loss(20000.0, qg_c=20e-9)) < 1e-18)
check("and it never decides anything: under 2% of the bridge across the whole sweep",
      all(r["gate_share_pct"] < 2.0 for r in _gd), [r["gate_share_pct"] for r in _gd])
check("what does decide something is the crossing, which the resistor moves by a factor of 20",
      _gd[0]["crossover_hz"] > 20.0 * _gd[-1]["crossover_hz"],
      (_gd[0]["crossover_hz"], _gd[-1]["crossover_hz"]))
for _line in _lo.gate_drive_markdown(_gd).splitlines():
    if _line.startswith("|"):
        check("the README quotes the gate-drive table", _line in _readme, _line)

_hr = thermal_estimate.headroom_table(motor_mod.get("servo-small"))
check("a hold time is a time to the rating from the believed temperature, and None below the continuous current",
      all(abs(r["hold_s"] - r["true_hold_s"]) < 1e-12 for r in _hr["rows"] if r["bias_k"] == 0.0)
      and thermal_estimate.headroom_s(motor_mod.get("servo-small"), 1.0, 40.0) is None
      and abs(_hr["continuous_a"] - 3.773) < 0.005, _hr["continuous_a"])
_five = {r["bias_k"]: r for r in _hr["rows"] if r["current_a"] == 5.0}
check("the estimate's own bias moves the hold the way it is dangerous: a colder belief grants time it does not have",
      _five[-5.1]["hold_s"] > _five[0.0]["hold_s"] > _five[5.1]["hold_s"]
      and 10.0 < _five[-5.1]["overrun_s"] < 14.0
      and abs(_five[5.1]["overrun_s"]) < abs(_five[-5.1]["overrun_s"]),
      {k: (v["hold_s"], v["overrun_s"]) for k, v in _five.items()})
for _line in thermal_estimate.headroom_markdown(_hr).splitlines():
    if _line.startswith("|"):
        check("the README quotes the headroom table", _line in _readme, _line)

_ag = adapt.adapt_from_estimate(motor_mod.get("5065-hub"))
check("an estimate that is right designs exactly the gains the true temperature does",
      abs([r for r in _ag["rows"] if r["bias_k"] == 0.0][0]["ki_ratio_to_truth"] - 1.0) < 1e-12)
check("a bias moves the integral gain by copper's own coefficient times the bias, and nothing else",
      abs([r for r in _ag["rows"] if r["bias_k"] == 5.1][0]["ki_ratio_to_truth"]
          - (1.0 + adapt.ALPHA_COPPER * 5.1 / (1.0 + adapt.ALPHA_COPPER * 80.0))) < 2e-3,
      [r["ki_ratio_to_truth"] for r in _ag["rows"]])
check("and the step does not notice: the rise is the same in every row and the settling moves by under a tenth of a millisecond",
      len({round(r["rise_s"], 9) for r in _ag["rows"]}) == 1
      and max(r["settling_s"] for r in _ag["rows"]) - min(r["settling_s"] for r in _ag["rows"]) < 1e-4,
      _ag["rows"])
check("the schedule is worth having: it settles the hot winding faster than the cold gains do",
      max(r["settling_s"] for r in _ag["rows"]) < _ag["cold"]["settling_s"], _ag["cold"])
for _line in adapt.adapt_from_estimate_markdown(_ag).splitlines():
    if _line.startswith("|"):
        check("the README quotes the gain-schedule table", _line in _readme, _line)

_fr = sim.floor_step_rows(motor_mod.get("5065-hub"))
check("the zero-floor row is the published runaway, to the digit",
      abs(_fr[0]["final_linear_a"] - 548.308) < 0.01 and not _fr[0]["settled_linear"],
      round(_fr[0]["final_linear_a"], 3))
check("a floor bounds the divergence without curing it, on the unsaturated gains",
      all(not r["settled_linear"] for r in _fr[:-1]) and _fr[-1]["settled_linear"],
      [r["settled_linear"] for r in _fr])
check("gains designed at the saturated inductance settle every floor, the control included",
      all(r["settled_designed"] for r in _fr), [round(r["final_designed_a"], 2) for r in _fr])
check("the incremental inductance rises with the floor and never crosses zero",
      all(_fr[k]["l_inc_uh"] < _fr[k + 1]["l_inc_uh"] for k in range(len(_fr) - 1))
      and all(r["l_inc_uh"] > 0.0 for r in _fr))
check("the floor is the curve the file published when it is zero",
      abs(sim.incremental_inductance_uh(120.0, 10.0, 20.0, 0.0)
          - 120.0 * (1.0 - 0.25) / (1.25 ** 2)) < 1e-12)
check("the README quotes the floor table",
      all(line in _readme for line in sim.floor_step_markdown(_fr).splitlines() if line.startswith("|")))

_m = re.search(r"tests/test_focsim\.py\s+# (\d+) checks", _readme)
_gr = _losses.gate_ring_rows()
check("the gate loop is damped by the resistor that sets the edge time, and rings below about an ohm",
      _gr[0]["peak_v"] > 1.5 * 12.0 and _gr[-1]["peak_v"] == 12.0,
      [round(r["peak_v"], 2) for r in _gr])
check("the ring frequency is the LC and does not move with the resistor",
      all(abs(r["ring_hz"] - _gr[0]["ring_hz"]) < 1e-6 for r in _gr), _gr[0]["ring_hz"])
check("the README quotes the gate-ring table",
      all(line in open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                    "README.md")).read()
          for line in _losses.gate_ring_markdown(_gr).splitlines() if line.startswith("|")))

# --- a limit on the reference, which is a different promise from a limit on the current ------
_rl = sim.reference_limit_rows(motor_mod.get("5065-hub"), 1000.0, i_ref=5.0, current_limit_a=5.0,
                               t_end=0.006)
check("the unlimited step overshoots its own current limit by a fifth at least",
      _rl[0]["peak_a"] > 1.2 * 5.0, _rl[0])
check("a reference ramp takes the peak down monotonically, to inside 2% of the reference",
      [r["peak_a"] for r in _rl] == sorted([r["peak_a"] for r in _rl], reverse=True)
      and _rl[-1]["peak_a"] < 1.02 * 5.0, [round(r["peak_a"], 2) for r in _rl])
check("and it costs rise time every step of the way",
      [r["t90_us"] for r in _rl] == sorted([r["t90_us"] for r in _rl])
      and _rl[-1]["t90_us"] > 5.0 * _rl[0]["t90_us"],
      [(r["slew_a_per_s"], r["t90_us"]) for r in _rl])
check("the README quotes the reference-limit table",
      all(line in _text for line in sim.reference_limit_markdown(_rl).splitlines()
          if line.startswith("|")))

# --- saturation: the loop a tuning becomes when the iron saturates ---------------------------
_sat = loops.saturation_rows(motor_mod.get("5065-hub"), bandwidth_hz=700.0, i_sat_a=20.0)
check("the incremental inductance is the unsaturated value at no current",
      abs(loops.incremental_inductance_uh(120.0, 0.0, 20.0) - 120.0) < 1e-12)
check("and a quarter of it at the knee, where the static inductance is half",
      abs(loops.incremental_inductance_uh(120.0, 20.0, 20.0) - 30.0) < 1e-12
      and abs(120.0 / (1.0 + 20.0 / 20.0) - 60.0) < 1e-12)
check("the loop designed at 700 Hz crosses over at 700 Hz when the winding is unsaturated",
      abs(_sat[0]["crossover_hz"] - 700.0) < 1.0, _sat[0]["crossover_hz"])
check("the crossover rises and the margin falls, monotonically, as the iron saturates",
      all(b["crossover_hz"] > a["crossover_hz"] and b["margin_deg"] < a["margin_deg"]
          for a, b in zip(_sat, _sat[1:])),
      [(round(r["crossover_hz"]), round(r["margin_deg"], 1)) for r in _sat])
check("and the loop at the knee has no margin left at all",
      [r for r in _sat if r["current_a"] == 20.0][0]["margin_deg"] < 0.0)
_focsim_readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                   "README.md"), encoding="utf-8").read()
check("the README quotes the saturation table, row for row",
      all(line in _focsim_readme
          for line in loops.saturation_markdown(_sat).splitlines() if line.startswith("|")))

# 100. the saturating plant: the control is the linear one, and the runaway is a runaway
_sat_rows = sim.saturated_step_rows(motor_mod.get("5065-hub"), 700.0)
_linear = [r for r in _sat_rows if r["knee_a"] is None]
check("the linear rows of the saturated sweep overshoot by the same percentage at every reference",
      len({round(r["overshoot_pct"], 6) for r in _linear}) == 1,
      [round(r["overshoot_pct"], 3) for r in _linear])
check("and a knee of None is the linear plant the rest of the module integrates, to the last digit",
      all(abs(r["peak_a"] - max(x["i"] for x in sim.sim_current_step(
              motor_mod.get("5065-hub"), 700.0, i_ref=r["i_ref"], t_end=0.01)["trace"])) < 1e-12
          for r in _linear),
      [round(r["peak_a"], 6) for r in _linear])
check("the overshoot grows with the reference once the knee is inside the plant",
      [r["overshoot_pct"] for r in _sat_rows if r["knee_a"] == 20.0]
      == sorted(r["overshoot_pct"] for r in _sat_rows if r["knee_a"] == 20.0),
      [round(r["overshoot_pct"], 1) for r in _sat_rows if r["knee_a"] == 20.0])
check("and at least one saturating row does not settle at all, which is the runaway the section claims",
      any(not r["settled"] for r in _sat_rows if r["knee_a"] is not None),
      [(r["knee_a"], r["i_ref"], round(r["final_a"], 1)) for r in _sat_rows if not r["settled"]])
check("the README quotes the saturated table and the paragraph that reads it",
      sim.saturated_step_markdown(_sat_rows) in readme)

# --- the fit on a winding that saturates --------------------------------------------------------
_sat = autotune.saturation_rows(motor_mod.get("5065-hub"))
_lin = [r for r in _sat if r["knee_a"] is None]
_deep = [r for r in _sat if r["knee_a"] is not None]
check("autotune on a linear winding: R and L come back to three figures at every step size",
      all(abs(r["l_ratio"] - 1.0) < 0.002 and abs(r["r_ohm"] / r["r_true_ohm"] - 1.0) < 0.002
          for r in _lin),
      [(r["step_fraction"], round(r["l_ratio"], 5)) for r in _lin])
check("autotune on a saturating winding: L comes back low, and lower the bigger the step",
      all(r["l_ratio"] < 0.96 for r in _deep)
      and all(_deep[i]["l_ratio"] > _deep[i + 1]["l_ratio"]
              for i in range(len(_deep) - 1) if _deep[i]["knee_a"] == _deep[i + 1]["knee_a"]))
check("what the fit returns is the static inductance at the current reached, not the incremental one",
      all(abs(r["l_ratio"] - r["l_static_ratio"]) < 0.03 for r in _deep)
      and all(r["l_incremental_ratio"] < 0.6 * r["l_ratio"] for r in _deep
              if r["step_fraction"] >= 0.75),
      [(round(r["l_ratio"], 3), round(r["l_static_ratio"], 3), round(r["l_incremental_ratio"], 3))
       for r in _deep if r["step_fraction"] >= 0.75])
check("the knee does not change the answer, only the current it happens at",
      all(abs(a["l_ratio"] - b["l_ratio"]) < 1e-3
          for a, b in zip([r for r in _deep if r["knee_a"] == 10.0],
                          [r for r in _deep if r["knee_a"] == 40.0])))
check("the residual is the fit's own warning: a milliamp on the linear winding, an amp on the knee",
      max(r["resid_rms_a"] for r in _lin) < 0.002
      and max(r["resid_rms_a"] for r in _deep) > 1.0)
check("the README quotes the saturated-fit table and the paragraph that reads it",
      autotune.saturation_markdown(_sat) in open(
          os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                       "README.md")).read())


# --- the cooling curve, and the duty cycle that follows -------------------------------------
_mo = motor_mod.get("servo-small")
_duty = winding.duty_cycle_rows(_mo)
check("the cooling curve is the closed form the model has, Rth Cth ln of the two rises",
      abs(_duty[0]["cool_s"] - winding.thermal_time_constant_s(_mo)
          * math.log((120.0 - 25.0) / (90.0 - 25.0))) < 1e-9)
_T, _dt, _cool = 120.0, 0.005, 0.0
while _T > 90.0:
    _T += _dt * (-(_T - 25.0) / _mo["rth_k_per_w"]) / _mo["cth_j_per_k"]
    _cool += _dt
check("and an Euler integration of the same ODE takes the same time to fall 30 K",
      abs(_cool - _duty[0]["cool_s"]) < 0.5, (_cool, _duty[0]["cool_s"]))
_mid = _duty[1]
_T, _dt, _hot = 90.0, 0.005, 0.0
while _T < 120.0:
    _T += _dt * (5.0 ** 2 * winding.r_at(_mo, _T) - (_T - 25.0) / _mo["rth_k_per_w"]) / _mo["cth_j_per_k"]
    _hot += _dt
check("the hold the table reports is the same integration, from the cycle's own start temperature",
      abs(_hot - _mid["hold_s"]) < 0.5, (_hot, _mid["hold_s"]))
check("a bigger pulse delivers less mean current, not more",
      all(b["mean_a"] < a["mean_a"] for a, b in zip(_duty, _duty[1:])),
      [(r["current_a"], round(r["mean_a"], 2)) for r in _duty])
check("and every cycle delivers less than the current the winding holds for ever",
      all(r["of_continuous"] < 1.0 for r in _duty),
      [(r["current_a"], round(r["of_continuous"], 3)) for r in _duty])
check("the README quotes the duty-cycle table and the paragraph that reads it",
      winding.duty_cycle_markdown(_duty) in open(os.path.join(
          os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "README.md")).read())


#: the count check is the last thing in this file on purpose: a check added below it would not be
#: counted, and the README would go on stating a number the file no longer runs
check("the reproduce block states the real number of checks",
      bool(_m) and int(_m.group(1)) == ran[0] + 1,
      "README says %s, file runs %d" % (_m.group(1) if _m else "nothing", ran[0] + 1))

print()
if fails:
    print("%d failure(s)" % len(fails))
    sys.exit(1)
print("all tests passed")
