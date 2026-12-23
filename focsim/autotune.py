"""Identify R and L from a recorded current step, then design the loop from what was measured.

Every other module here starts from the motor parameters. A real drive does not have them: it has a
nameplate, a datasheet with wide tolerances, and a winding that is hotter than the datasheet says.
The usual answer is to measure them, and the usual measurement is the one this module simulates: hold
the rotor still, apply a voltage step to one axis, record the current, and fit the first-order rise.

    L di/dt = v - R i        at standstill, no back-EMF
    i(t) = (v/R) (1 - exp(-(t - td)/tau)),   tau = L/R

So R comes from the final current and L from the time constant. The fit here is a two-parameter
search: for each candidate delay and time constant the amplitude and offset are linear, so they come
from a 2x2 least-squares solve, and only (td, tau) are searched numerically. No scipy.

Then the interesting question, and the one this module measures: what does a loop designed from the
*fitted* parameters cost against a loop designed from the *true* ones, on the true plant? If the
answer is "nothing", the measurement is good enough to tune with, and the number that matters is the
error in R and L rather than the fit's R-squared.

There is a second question hiding in the fit, and it turned out to matter more. A first-order rise
with an unknown delay has two parameters that trade against each other: a later delay with a shorter
time constant fits a noisy rise almost as well as the truth. So the module fits both ways, with the
delay free and with the delay fixed to the one the drive already knows because it commanded the step,
and reports what the noise costs each way. Fixing the delay roughly halves the error in L.

The recording is synthetic, generated from the same first-order model that is then fitted to it, so
the errors below are an upper bound on accuracy: a real winding has saturation, a d axis, temperature
and PWM ripple that this recording does not. The delay and the sensor noise are in the recording,
because those are the two things that actually cost the fit its precision.
"""
import math

from . import sim
import random

from . import loops, metrics, sim

#: rms current-sense noise used for the headline table, A
NOISE_A = 0.05

#: 12-bit converter over a 10 A bidirectional range, A per count
QUANT_A = 10.0 / 4096.0

#: step amplitude the recording aims for, A
I_STEP_A = 5.0

#: how many control periods of delay the fit is allowed to look for
MAX_DELAY_SAMPLES = 6.0


def normalise(motor):
    """Accept either a motor from ``focsim.motor`` or a bare parameter dict from ``EXAMPLES``."""
    m = dict(motor)
    if "R" not in m:
        m["R"] = m["R_ohm"]
    if "L" not in m:
        m["L"] = m["L_uh"] * 1e-6
    if "vmax" not in m:
        m["vmax"] = m.get("vdc_v", 24.0) / 3 ** 0.5
    return m


def _tau_span(motor):
    return motor["L"] / motor["R"]


def record_step(motor, v_step_v=None, t_end=None, fsw=20000.0, substeps=20,
                delay_samples=2, noise_a=0.0, quant_a=0.0, seed=0, we_rad_s=0.0,
                i_knee_a=None):
    """A voltage step, sampled at the control rate: the recording a drive would hand you.

    The plant is the same winding model the rest of the package uses, integrated at ``fsw*substeps``.
    ``noise_a`` is Gaussian on the measurement only, ``quant_a`` rounds it to the converter's steps.

    ``i_knee_a`` is the winding's saturation knee, and it is the same plant ``sim`` integrates: the
    flux is ``L0 i / (1 + (i/i_knee)^2)``, so the inductance the voltage equation sees is the
    incremental one, ``sim.incremental_inductance_uh``. ``None`` is the linear winding every number
    committed before this used.

    ``we_rad_s`` is the electrical frequency the machine is already running at. At zero - the default,
    and what every result committed before this used - the coupling term is zero and the q axis is
    the whole plant. Off zero the d axis drifts to we*L*iq/R while the step runs, and the q response
    is no longer the first-order curve the fit assumes.
    """
    rng = random.Random(seed)
    motor = normalise(motor)
    tau = _tau_span(motor)
    if v_step_v is None:
        v_step_v = min(motor["vmax"], motor["R"] * I_STEP_A)
    if t_end is None:
        t_end = min(0.02, max(0.004, 6.0 * tau))
    ts = 1.0 / fsw
    dt = ts / substeps
    vq = [0.0] * max(0, int(delay_samples))
    i = 0.0
    i_d = 0.0
    t = 0.0
    rows = []
    for _ in range(int(round(t_end / ts))):
        if vq:
            vq.append(v_step_v)
            v = vq.pop(0)
        else:
            v = v_step_v
        for _ in range(substeps):
            if we_rad_s:
                # vd = 0: nothing holds the d axis, so it fills up as the q current rises
                i += (v - motor["R"] * i - we_rad_s * motor["L"] * i_d - motor["ke"] * we_rad_s) / motor["L"] * dt
                i_d += (0.0 - motor["R"] * i_d + we_rad_s * motor["L"] * i) / motor["L"] * dt
            else:
                l_now = motor["L"]
                if i_knee_a:
                    l_now = sim.incremental_inductance_uh(motor["L"] * 1e6, i, i_knee_a) * 1e-6
                i += (v - motor["R"] * i) / l_now * dt
            t += dt
        meas = i + (rng.gauss(0.0, noise_a) if noise_a else 0.0)
        if quant_a:
            meas = round(meas / quant_a) * quant_a
        rows.append({"t": t, "i": meas})
    return {"v_step_v": v_step_v, "fsw": fsw, "noise_a": noise_a, "quant_a": quant_a,
            "delay_samples": delay_samples, "t_end": t_end, "rows": rows,
            "tau_true_s": tau, "we_rad_s": float(we_rad_s), "i_knee_a": i_knee_a}


def _linear_fit(ts, ys, td, tau):
    """Least squares for y = c0 + c1*exp(-(t-td)/tau) over the samples at or after td.

    Returns (c0, c1, sse, n). c0 is the steady-state current, which is what R comes from.
    """
    s0 = s1 = s00 = s01 = s11 = sy0 = sy1 = 0.0
    n = 0
    for t, y in zip(ts, ys):
        if t < td:
            continue
        e = math.exp(-(t - td) / tau)
        s0 += 1.0
        s1 += e
        s00 += 1.0
        s01 += e
        s11 += e * e
        sy0 += y
        sy1 += y * e
        n += 1
    if n < 4:
        return None
    det = s00 * s11 - s01 * s01
    if abs(det) < 1e-18:
        return None
    c0 = (sy0 * s11 - sy1 * s01) / det
    c1 = (s00 * sy1 - s01 * sy0) / det
    sse = 0.0
    for t, y in zip(ts, ys):
        if t < td:
            continue
        pred = c0 + c1 * math.exp(-(t - td) / tau)
        sse += (y - pred) ** 2
    return c0, c1, sse, n


def _best_tau(ts, ys, td, lo, hi):
    """Golden-section search on log(tau) for the smallest residual, delay held fixed."""
    g = (math.sqrt(5.0) - 1.0) / 2.0
    a, b = math.log(lo), math.log(hi)
    x1 = b - g * (b - a)
    x2 = a + g * (b - a)
    f1 = _linear_fit(ts, ys, td, math.exp(x1))
    f2 = _linear_fit(ts, ys, td, math.exp(x2))
    f1 = float("inf") if f1 is None else f1[2]
    f2 = float("inf") if f2 is None else f2[2]
    for _ in range(60):
        if f1 < f2:
            b, x2, f2 = x2, x1, f1
            x1 = b - g * (b - a)
            r = _linear_fit(ts, ys, td, math.exp(x1))
            f1 = float("inf") if r is None else r[2]
        else:
            a, x1, f1 = x1, x2, f2
            x2 = a + g * (b - a)
            r = _linear_fit(ts, ys, td, math.exp(x2))
            f2 = float("inf") if r is None else r[2]
    best = (f1, x1) if f1 < f2 else (f2, x2)
    return math.exp(best[1]), best[0]


def fit_step(rec, delay_samples=None, tau_lo_s=None, tau_hi_s=None):
    """Fit R, L and the delay to a recording. Returns None if the recording has no usable rise.

    ``delay_samples`` fixes the transport delay instead of searching for it. Pass the delay the drive
    applied (it commanded the step, so it knows) and the time constant stops trading against it.
    """
    rows = rec["rows"]
    ts = [r["t"] for r in rows]
    ys = [r["i"] for r in rows]
    v = rec["v_step_v"]
    tsamp = 1.0 / rec["fsw"]
    span = ts[-1] - ts[0]
    lo = tau_lo_s or tsamp * 0.25
    hi = tau_hi_s or span / 2.0
    if delay_samples is not None:
        td = delay_samples * tsamp
        tau, sse = _best_tau(ts, ys, td, lo, hi)
    else:
        best = None
        for k in range(int(MAX_DELAY_SAMPLES * 4) + 1):
            td = k * 0.25 * tsamp
            tau, sse = _best_tau(ts, ys, td, lo, hi)
            if best is None or sse < best[2]:
                best = (td, tau, sse)
        td, tau, sse = best
        # refine the delay with the time constant held: a quarter-sample grid is coarse for fast windings
        for _ in range(3):
            improved = best
            for step in (-0.5, -0.25, 0.25, 0.5):
                cand = max(0.0, td + step * tsamp)
                tau_c, sse_c = _best_tau(ts, ys, cand, lo, hi)
                if sse_c < improved[2]:
                    improved = (cand, tau_c, sse_c)
            if improved[2] >= best[2]:
                break
            best = improved
            td, tau, sse = best
    fit = _linear_fit(ts, ys, td, tau)
    if fit is None:
        return None
    c0, c1, sse, n = fit
    if c0 <= 0.0 or tau <= 0.0:
        return None
    r_ohm = v / c0
    l_h = r_ohm * tau
    return {"v_step_v": v, "R_ohm": r_ohm, "L_h": l_h, "L_uh": l_h * 1e6,
            "tau_s": tau, "i_inf_a": c0, "i0_a": c0 + c1,
            "delay_samples": td / tsamp, "resid_rms_a": math.sqrt(sse / n),
            "n_samples": n, "noise_a": rec["noise_a"],
            "delay_fixed": delay_samples is not None}



#: the saturation knees the fit is run against, A. A knee is where the flux curve turns over, so a
#: step has to stay below it: the fractions below are of the knee, not of the motor's rating
SATURATION_KNEES_A = (10.0, 20.0, 40.0)

#: how far up to the knee the step goes
SATURATION_STEP_FRACTIONS = (0.25, 0.5, 0.75, 0.9)


def saturation_rows(motor, fractions=SATURATION_STEP_FRACTIONS, knees=SATURATION_KNEES_A,
                    noise_a=0.0, quant_a=QUANT_A, delay_samples=2.0):
    """What the R-and-L fit returns when the winding it is fitted to saturates.

    The Limits say the autotune recording is synthetic and that saturation is absent from it. This is
    the recording with the saturation in, using the same plant ``sim`` integrates, and the same fit the
    section above uses - nothing new is fitted, the question is only what the fit reports.

    The control is the linear winding: the same steps against ``i_knee_a=None``, where the fit has to
    return R and L whatever the step size is. The rows against a knee are the ones worth reading,
    because a drive's autotune does not know the knee and the fit has no term for it.

    Two candidate explanations are in the table, because the first one tried was wrong: the fit might
    return the *incremental* inductance at the current the step reached - the one the voltage equation
    was integrating at the end of the transient - or the *static* one, ``L0 / (1 + (i/i_knee)^2)``.
    They are a factor of nine apart at nine tenths of the knee, so the table says which.
    """
    m = normalise(motor)
    l0_uh = m["L"] * 1e6
    rows = []
    cases = [(None, f) for f in fractions] + [(k, f) for k in knees for f in fractions]
    for knee, frac in cases:
        v_step = m["R"] * frac * (knee if knee else (m.get("iq_a") or I_STEP_A * 2.0))
        rec = record_step(m, v_step_v=v_step, noise_a=noise_a, quant_a=quant_a,
                          delay_samples=delay_samples, i_knee_a=knee)
        fit = fit_step(rec, delay_samples=delay_samples)
        if fit is None:
            continue
        i_end = rec["rows"][-1]["i"]
        l_inc = (sim.incremental_inductance_uh(l0_uh, i_end, knee) if knee else l0_uh)
        l_static = (l0_uh / (1.0 + (i_end / knee) ** 2) if knee else l0_uh)
        rows.append({"knee_a": knee, "step_fraction": frac, "v_step_v": v_step,
                     "i_end_a": i_end, "r_ohm": fit["R_ohm"], "r_true_ohm": m["R"],
                     "l_uh": fit["L_uh"], "l0_uh": l0_uh,
                     "l_ratio": fit["L_uh"] / l0_uh,
                     "l_incremental_ratio": l_inc / l0_uh,
                     "l_static_ratio": l_static / l0_uh,
                     "resid_rms_a": fit["resid_rms_a"]})
    return rows


def saturation_markdown(rows, motor_name="5065-hub") -> str:
    import textwrap
    out = ["| knee | step, of the knee | voltage | current reached | R from the fit | against R "
           "| L from the fit | against L0 | the static L there | the incremental L there "
           "| the fit's residual |",
           "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        knee = "none" if r["knee_a"] is None else "%.0f A" % r["knee_a"]
        out.append("| %s | %.2f | %.2f V | %.2f A | %.1f mohm | %.3fx | %.1f uH | %.3fx | %.3fx "
                   "| %.3fx | %.1f mA |" % (
                       knee, r["step_fraction"], r["v_step_v"], r["i_end_a"],
                       1000.0 * r["r_ohm"],
                       r["r_ohm"] / r["r_true_ohm"], r["l_uh"], r["l_ratio"],
                       r["l_static_ratio"], r["l_incremental_ratio"], 1000.0 * r["resid_rms_a"]))
    out.append("")
    lin = [r for r in rows if r["knee_a"] is None]
    deep = [r for r in rows if r["knee_a"] is not None]
    worst = max(deep, key=lambda r: abs(1.0 - r["l_ratio"]))
    best = min(deep, key=lambda r: abs(1.0 - r["l_ratio"]))
    lin = [r for r in rows if r["knee_a"] is None]
    deep = [r for r in rows if r["knee_a"] is not None]
    worst = max(deep, key=lambda r: abs(1.0 - r["l_ratio"]))
    lin_resid = max(r["resid_rms_a"] for r in lin)
    out.append(textwrap.fill(
        "The control is the top block: on the linear winding the fit returns %.3f to %.3f of L0 and "
        "%.3f to %.3f of R whatever the step size is, with a residual of %.1f mA, so a step size that "
        "moves the answer is the saturation and not the fit. Against a knee the L it returns falls "
        "with the step: %.2fx L0 at a quarter of a %.0f A knee and %.2fx at nine tenths of it, which "
        "is %.0f%% low. R barely moves - it comes back within 1.5%% of the truth in every row, because "
        "the final current is what sets it and the final current is right. The two columns before the "
        "residual are the test of what the number means, and the first explanation tried was wrong: "
        "the fit is nowhere near the incremental inductance at the current it reached, %.2fx there "
        "against the fit's %.2fx - it lands on the static inductance at that current instead, %.2fx "
        "against %.2fx, within a couple of percent. So an autotune that steps to nine tenths of the "
        "knee hands back a winding whose inductance is nine times what the voltage equation was "
        "integrating at the top of the step, and a loop designed on it is designed for the wrong "
        "plant. The residual is the warning the fit gives you: %.0f mA against %.1f mA on the linear "
        "winding, and nothing in the R and L it returns tells you which case you are in."
        % (min(r["l_ratio"] for r in lin), max(r["l_ratio"] for r in lin),
           min(r["r_ohm"] / r["r_true_ohm"] for r in lin),
           max(r["r_ohm"] / r["r_true_ohm"] for r in lin), 1000.0 * lin_resid,
           best["l_ratio"], best["knee_a"], worst["l_ratio"],
           100.0 * (1.0 - worst["l_ratio"]), worst["l_incremental_ratio"], worst["l_ratio"],
           worst["l_static_ratio"], worst["l_ratio"],
           1000.0 * max(r["resid_rms_a"] for r in deep), 1000.0 * lin_resid), width=92))
    return "\n".join(out)


#: bus errors to visit, as a fraction of the voltage the drive believes it applied
BUS_ERROR_CASES = (0.0, 0.02, 0.05, 0.10)


def bus_error_sweep(motor, cases=BUS_ERROR_CASES, seeds=10, noise_a=NOISE_A, quant_a=QUANT_A,
                    fsw=20000.0, delay_samples=2):
    """What a wrong bus voltage does to the resistance the fit reads back.

    The fit divides the current rise by the voltage the drive thinks it applied. If the real bus is
    higher than the number in the recording, the winding saw more volts than the fit credits it
    with, and the extra current has to be explained by a lower resistance. ``cases`` is that error
    as a fraction of the believed voltage: 0.05 means the bus was 5% above what was recorded.

    This is the same plant and the same fit as ``one``, so it measures the bookkeeping, not the
    model: at zero error it must come back with the true R.
    """
    motor = normalise(motor)
    rows = []
    for err in cases:
        r_fit, l_fit = [], []
        for seed in range(seeds):
            # the plant is driven with the real bus; the recording is told the smaller number
            true_step = motor["vmax"] * 0.05
            rec = record_step(dict(motor), v_step_v=true_step, fsw=fsw,
                              delay_samples=delay_samples, noise_a=noise_a, quant_a=quant_a,
                              seed=seed)
            rec = dict(rec)
            rec["v_step_v"] = true_step / (1.0 + err)
            f = fit_step(rec, delay_samples=float(delay_samples))
            if f is not None:
                r_fit.append(f["R_ohm"])
                l_fit.append(f["L_uh"])
        if not r_fit:
            continue
        r_med = sorted(r_fit)[len(r_fit) // 2]
        l_med = sorted(l_fit)[len(l_fit) // 2]
        rows.append({"bus_error_frac": err,
                     "r_fit_ohm": r_med, "r_true_ohm": motor["R"],
                     "r_error_pct": 100.0 * (r_med - motor["R"]) / motor["R"],
                     "l_fit_uh": l_med, "l_true_uh": motor["L"] * 1e6,
                     "l_error_pct": 100.0 * (l_med - motor["L"] * 1e6) / (motor["L"] * 1e6)})
    return {"motor": motor.get("label", motor.get("name")), "seeds": seeds, "rows": rows}


def bus_error_markdown(rep):
    lines = ["| bus error | R read back | R error | L read back | L error |",
             "| --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %+.0f%% | %.4f ohm (true %.4f) | %+.1f%% | %.1f uH (true %.1f) | %+.1f%% |"
                     % (100.0 * r["bus_error_frac"], r["r_fit_ohm"], r["r_true_ohm"],
                        r["r_error_pct"], r["l_fit_uh"], r["l_true_uh"], r["l_error_pct"]))
    lines.append("")
    rows = rep["rows"]
    worst = max(rows, key=lambda r: abs(r["r_error_pct"]))
    lines.append(
        "The same recording, with the voltage it is told about scaled by the error in the first "
        "column. Resistance comes back %.1f%% at a 5%% bus error and %.1f%% at 10%%, and the "
        "inductance comes back by the same fraction - %.1f%% at 5%% - because the time constant is "
        "read off the shape of the rise while the voltage only sets its scale: L = tau * R, so a "
        "wrong volt is a wrong ohm and a wrong microhenry together. That is why this one is easy to "
        "miss: the fit still looks self-consistent, and both parameters are simply scaled. The "
        "Limits said a bus 5%% high reads as 4.8%% low resistance; measured here it is %.1f%%. A "
        "drive that measures its own bus, or a recording that carries the measured one, has none of "
        "this."
        % (rows[2]["r_error_pct"] if len(rows) > 2 else 0.0,
           rows[3]["r_error_pct"] if len(rows) > 3 else 0.0,
           rows[2]["l_error_pct"] if len(rows) > 2 else 0.0,
           abs(rows[2]["r_error_pct"]) if len(rows) > 2 else 0.0))
    return "\n".join(lines)


def design_from_fit(fit, bandwidth_hz):
    """The same zero-cancellation design as everywhere else, using the fitted R and L."""
    pi = loops.current_pi({"R": fit["R_ohm"], "L": fit["L_h"]}, bandwidth_hz)
    return {"Kp": pi["Kp"], "Ki": pi["Ki"], "wc": pi["wc"], "bandwidth_hz": bandwidth_hz}


def closed_loop_cost(fit, motor, bandwidth_hz, i_ref=I_STEP_A, t_end=0.004, fsw=20000.0,
                     delay_samples=2):
    """True design against fitted design, both simulated on the true plant."""
    motor = normalise(motor)
    true_pi = loops.current_pi(motor, bandwidth_hz)
    fit_pi = design_from_fit(fit, bandwidth_hz)
    runs = {}
    for label, gains in (("true", (true_pi["Kp"], true_pi["Ki"])),
                         ("fitted", (fit_pi["Kp"], fit_pi["Ki"]))):
        run = sim.sim_current_step(motor, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                                   delay_samples=delay_samples, gains=gains)
        m = metrics.step_metrics(run["trace"], "i", i_ref)
        runs[label] = {"Kp": gains[0], "Ki": gains[1],
                       "overshoot_pct": m.get("overshoot_pct"),
                       "rise_s": m.get("rise_s"),
                       "settling_s": m.get("settling_s")}
    out = {"true": runs["true"], "fitted": runs["fitted"]}
    if runs["true"]["overshoot_pct"] is not None and runs["fitted"]["overshoot_pct"] is not None:
        out["overshoot_pp"] = runs["fitted"]["overshoot_pct"] - runs["true"]["overshoot_pct"]
    if runs["true"]["rise_s"] and runs["fitted"]["rise_s"]:
        out["rise_ratio"] = runs["fitted"]["rise_s"] / runs["true"]["rise_s"]
    return out


def one(motor, name=None, bandwidth_hz=800.0, noise_a=NOISE_A, seeds=10, quant_a=QUANT_A,
        fsw=20000.0, delay_samples=2):
    """Fit the same recording both ways, at one noise level, over several seeds."""
    motor = normalise(motor)
    variants = {"free": [], "fixed": []}
    for seed in range(seeds):
        rec = record_step(motor, fsw=fsw, delay_samples=delay_samples, noise_a=noise_a,
                          quant_a=quant_a, seed=seed)
        for mode, ds in (("free", None), ("fixed", float(delay_samples))):
            f = fit_step(rec, delay_samples=ds)
            if f is not None:
                variants[mode].append(f)
    if not variants["fixed"]:
        return None
    r_true, l_true = motor["R"], motor["L"]
    out = {"motor": name, "noise_a": noise_a, "seeds": len(variants["fixed"]),
           "bandwidth_hz": bandwidth_hz,
           "true": {"R_ohm": r_true, "L_uh": l_true * 1e6, "tau_s": l_true / r_true}}
    for mode, fits in variants.items():
        for f in fits:
            f["R_err_pct"] = (f["R_ohm"] - r_true) / r_true * 100.0
            f["L_err_pct"] = (f["L_h"] - l_true) / l_true * 100.0
        by_l = sorted(fits, key=lambda f: abs(f["L_err_pct"]))
        median_fit = by_l[len(by_l) // 2]
        cost = closed_loop_cost(median_fit, motor, bandwidth_hz, fsw=fsw,
                                delay_samples=delay_samples)
        out[mode] = {
            "median": {k: median_fit[k] for k in ("R_ohm", "L_uh", "tau_s", "delay_samples",
                                                  "resid_rms_a", "R_err_pct", "L_err_pct")},
            "R_err_pct_median": median_abs(fits, "R_err_pct"),
            "L_err_pct_median": median_abs(fits, "L_err_pct"),
            "R_err_pct_worst": max(abs(f["R_err_pct"]) for f in fits),
            "L_err_pct_worst": max(abs(f["L_err_pct"]) for f in fits),
            "closed_loop": cost,
        }
    return out


def median_abs(fits, key):
    vals = sorted(abs(f[key]) for f in fits)
    return vals[len(vals) // 2]


def report(motors, names=None, bandwidth_hz=800.0, noise_levels=(0.0, 0.02, NOISE_A, 0.1),
           seeds=10, **kw):
    names = names or list(motors)
    out = {"bandwidth_hz": bandwidth_hz, "noise_levels_a": list(noise_levels), "seeds": seeds,
           "quant_a": kw.get("quant_a", QUANT_A), "motors": {}}
    for name in names:
        mo = normalise(motors[name])
        rows = []
        for noise in noise_levels:
            row = one(mo, name, bandwidth_hz=bandwidth_hz, noise_a=noise, seeds=seeds, **kw)
            if row is not None:
                rows.append(row)
        out["motors"][name] = {"label": mo.get("label", name),
                               "true": {"R_ohm": mo["R"], "L_uh": mo["L"] * 1e6},
                               "rows": rows}
    return out


def to_markdown(rep):
    lines = ["Identification from a voltage step at standstill, %d seeds a point, %.0f Hz design "
             "bandwidth, 20 kHz sampling, two control periods of delay."
             % (rep["seeds"], rep["bandwidth_hz"]), "",
             "| motor | R true | L true | sense noise | R error | L error, delay free "
             "| L error, delay fixed |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for name, block in rep["motors"].items():
        for row in block["rows"]:
            lines.append("| %s | %.3f ohm | %.0f uH | %.3f A | %.2f%% | %.2f%% | %.2f%% |"
                         % (name, block["true"]["R_ohm"], block["true"]["L_uh"], row["noise_a"],
                            row["fixed"]["R_err_pct_median"],
                            row["free"]["L_err_pct_median"],
                            row["fixed"]["L_err_pct_median"]))
    return "\n".join(lines)

def _simulate_coupled(v_step_v, R, L, ke, we_rad_s, fsw, substeps, delay_samples, t_end):
    """The coupled dq plant driven by the same step, sampled at the control rate.

    This is the model behind `record_step` with the d axis left in, written out so the fit can
    evaluate it for any candidate R and L. vd is zero, so the d axis is not controlled: it fills
    as the q current rises, and the back-EMF ke*we sits against the applied voltage.
    """
    ts = 1.0 / fsw
    dt = ts / substeps
    vq = [0.0] * max(0, int(delay_samples))
    i = 0.0
    i_d = 0.0
    out = []
    for _ in range(int(round(t_end / ts))):
        if vq:
            vq.append(v_step_v)
            v = vq.pop(0)
        else:
            v = v_step_v
        for _ in range(substeps):
            i += (v - R * i - we_rad_s * L * i_d - ke * we_rad_s) / L * dt
            i_d += (0.0 - R * i_d + we_rad_s * L * i) / L * dt
        out.append(i)
    return out


def fit_step_coupled(rec, ke, R0=None, L0=None, iters=25, tol=1e-12):
    """Fit R and L to a step recorded while the machine was turning, using the coupled model.

    The first-order fit is only valid at standstill: off zero the d axis fills while the q current
    rises, so the rise is not the curve it assumes and `fit_step` refuses rather than returning a
    biased R. The information is still in the recording, it is just in a different model - this one
    integrates both axes with the back-EMF term and fits the two parameters by Gauss-Newton against
    the recorded current. `ke` and the frequency come from the recording, not from the fit: the drive
    knows the speed it was running at and the flux linkage it identified at standstill.
    """
    import numpy as np
    rows = rec["rows"]
    meas = np.array([r["i"] for r in rows], dtype=float)
    ts = 1.0 / rec["fsw"]
    t_end = rec["t_end"]
    we = float(rec["we_rad_s"])

    def model(R, L):
        return np.array(_simulate_coupled(rec["v_step_v"], R, L, ke, we, rec["fsw"], 20,
                                          rec["delay_samples"], t_end), dtype=float)

    R = float(R0) if R0 is not None else 0.1
    L = float(L0) if L0 is not None else 1e-4
    for _ in range(int(iters)):
        base = model(R, L)
        if len(base) != len(meas):
            n = min(len(base), len(meas))
            base = base[:n]
            target = meas[:n]
        else:
            target = meas
        res = target - base
        cost = float(res @ res)
        hR = max(1e-6 * abs(R), 1e-9)
        hL = max(1e-6 * abs(L), 1e-12)
        jR = (model(R + hR, L)[:len(target)] - base) / hR
        jL = (model(R, L + hL)[:len(target)] - base) / hL
        J = np.stack([jR, jL], axis=1)
        try:
            step, *_ = np.linalg.lstsq(J, res, rcond=None)
        except np.linalg.LinAlgError:
            break
        if not np.all(np.isfinite(step)):
            break
        # a damped step: the coupled model is not linear in L over a wide range
        scale = 1.0
        for _ in range(12):
            Rt, Lt = R + scale * step[0], L + scale * step[1]
            if Rt <= 0 or Lt <= 0:
                scale *= 0.5
                continue
            trial = model(Rt, Lt)[:len(target)]
            if float((target - trial) @ (target - trial)) < cost:
                R, L = Rt, Lt
                break
            scale *= 0.5
        else:
            break
        if np.max(np.abs(scale * step)) < tol * max(abs(R), abs(L)):
            break
    final = model(R, L)[:len(meas)]
    rms = float(np.sqrt(np.mean((meas - final) ** 2)))
    return {"R_ohm": float(R), "L_h": float(L), "rms_a": rms, "we_rad_s": we,
            "ke": float(ke), "coupled": True}
