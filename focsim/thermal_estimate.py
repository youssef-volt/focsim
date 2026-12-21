"""The winding's temperature from the drive's own voltage and current, with no sensor.

The Limits say nothing here fits a temperature from R while the loop runs, which is what a derating
schedule would need. This is the smallest thing that does: at a steady operating point the q-axis
voltage the drive applied is ``R i + ke wm``, so a regression of the applied voltage on the measured
current over a settled window gives R, and copper's own coefficient turns R into a temperature.

Two things it cannot do without help. The regression needs ``ke wm``, so the speed has to be known -
at standstill that term vanishes and the estimate is exact in principle. And everything the drive
does not model sits in the same place as R: a bridge resistance in series with the winding is
indistinguishable from a hotter winding, and on this motor one milliohm is four kelvin. That is the
number that decides whether an R-based estimate is a thermometer or a guess.
"""

from __future__ import annotations

import math

#: copper's resistance coefficient, per kelvin, from 20 C
ALPHA_CU_PER_K = 0.00393
#: the temperature the winding's own resistance is quoted at
R_REF_C = 20.0


def resistance_from_trace(trace, ke, wm=0.0, skip_frac=0.5):
    """R from the applied voltage and the current, over the part of the run that has settled.

    Least squares through the origin on ``v - ke wm = R i``: with the current held at a reference the
    two are proportional, and the slope is the resistance. ``skip_frac`` drops the transient, where
    the inductance still carries voltage that is not resistance.
    """
    rows = trace[int(len(trace) * skip_frac):]
    if not rows:
        raise ValueError("no settled samples in the trace")
    num = sum(r["i"] * (r["v"] - ke * wm) for r in rows)
    den = sum(r["i"] * r["i"] for r in rows)
    if den == 0.0:
        raise ValueError("the current is zero over the window")
    return num / den


def temperature_from_resistance(r_ohm, r_ref_ohm, r_ref_c=R_REF_C, alpha=ALPHA_CU_PER_K):
    """The winding temperature this resistance implies, C."""
    return r_ref_c + (r_ohm / r_ref_ohm - 1.0) / alpha


def estimate_table(motor, temps_c=(25.0, 60.0, 100.0, 120.0), i_ref=5.0, noise_a=0.02,
                   bridge_ohm=0.0, fsw=20000.0, t_end=0.020, seed=0):
    """Estimated against true winding temperature, with and without a bridge resistance in the way.

    ``bridge_ohm`` is a resistance in series with the winding that the drive does not model: it
    appears in the voltage the drive applied but not in the motor dict the estimator is told about, so
    it biases R by exactly its own value - which is the honest way to price the assumption.
    """
    from . import sim
    rows = []
    r_ref = motor["R"]
    for t_c in temps_c:
        r_true = r_ref * (1.0 + ALPHA_CU_PER_K * (t_c - R_REF_C))
        hot = dict(motor)
        hot["R"] = r_true + bridge_ohm
        run = sim.sim_current_step(hot, bandwidth_hz=700.0, i_ref=i_ref, fsw=fsw,
                                   t_end=t_end, noise_a=noise_a, seed=seed)
        r_hat = resistance_from_trace(run["trace"], motor["ke"], wm=0.0)
        rows.append({"t_true_c": t_c, "r_true_ohm": r_true,
                     "r_hat_ohm": r_hat, "t_hat_c": temperature_from_resistance(r_hat, r_ref),
                     "error_k": temperature_from_resistance(r_hat, r_ref) - t_c})
    return {"rows": rows, "bridge_ohm": bridge_ohm, "noise_a": noise_a, "i_ref": i_ref,
            "alpha_per_k": ALPHA_CU_PER_K, "r_ref_ohm": r_ref}


def estimate_markdown(rep) -> str:
    lines = ["| true winding | true R | estimated R | estimated winding | error |",
             "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.0f C | %.4f ohm | %.4f ohm | %.1f C | %+.1f K |" % (
            r["t_true_c"], r["r_true_ohm"], r["r_hat_ohm"], r["t_hat_c"], r["error_k"]))
    return "\n".join(lines)


def noise_table(motor, t_c=100.0, noises=(0.02, 0.1, 0.5), seeds=range(5), i_ref=5.0,
                fsw=20000.0, t_end=0.020):
    """How much of the estimate is the shunt's noise: the spread over seeds at one temperature."""
    from . import sim
    r_ref = motor["R"]
    r_true = r_ref * (1.0 + ALPHA_CU_PER_K * (t_c - R_REF_C))
    hot = dict(motor)
    hot["R"] = r_true
    rows = []
    for noise in noises:
        ests = []
        for seed in seeds:
            run = sim.sim_current_step(hot, bandwidth_hz=700.0, i_ref=i_ref, fsw=fsw,
                                       t_end=t_end, noise_a=noise, seed=seed)
            r_hat = resistance_from_trace(run["trace"], motor["ke"], wm=0.0)
            ests.append(temperature_from_resistance(r_hat, r_ref))
        rows.append({"noise_a": noise, "mean_c": sum(ests) / len(ests),
                     "spread_k": max(ests) - min(ests)})
    return {"rows": rows, "t_true_c": t_c}


def noise_markdown(rep) -> str:
    lines = ["| current-sense noise | mean estimate | spread over five seeds |",
             "| ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.2f A | %.1f C | %.2f K |" % (r["noise_a"], r["mean_c"], r["spread_k"]))
    return "\n".join(lines)

def headroom_s(motor, i_a, t_believed_c, limit_c=None):
    """How long a current may be held, if the winding is at the temperature the drive believes.

    This is where the estimate belongs if it is to be a limit rather than a display. A steady-state
    limit does not need the estimate at all - the current that settles at the rating is a property of
    the motor - but a *transient* allowance does: a winding that is still cool may hold more than its
    continuous current for as long as it takes to get hot, and how long that is depends entirely on
    where it starts. So the believed temperature is the start of the run, and the answer is the time
    to the rating from there.
    """
    from . import winding
    lim = winding.LIMIT_C if limit_c is None else limit_c
    return winding.time_to_c(motor, i_a, lim, ambient_c=t_believed_c)


def headroom_table(motor, currents=(5.0, 8.0, 12.0), t_true_c=40.0, biases_k=(0.0, -5.1, 5.1),
                   limit_c=None):
    """The hold time the estimate grants against the hold time the winding actually has.

    The estimate's own error is 5.1 K per milliohm of unmodelled series resistance. Fed into a
    steady-state limit that error would be invisible, because a steady-state limit does not use it;
    fed into a hold time it is the whole answer, and the table says by how much, in seconds and in the
    direction that matters - a winding believed cooler than it is gets a hold time it does not have.
    """
    from . import winding
    lim = winding.LIMIT_C if limit_c is None else limit_c
    rows = []
    for i_a in currents:
        t_true = headroom_s(motor, i_a, t_true_c, lim)
        for bias in biases_k:
            believed = t_true_c + bias
            t_bel = headroom_s(motor, i_a, believed, lim)
            if t_bel is None or t_true is None:
                rows.append({"current_a": i_a, "bias_k": bias, "t_believed_c": believed,
                             "hold_s": t_bel, "true_hold_s": t_true, "overrun_s": None,
                             "share": None, "continuous": t_true is None})
                continue
            rows.append({"current_a": i_a, "bias_k": bias, "t_believed_c": believed,
                         "hold_s": t_bel, "true_hold_s": t_true,
                         "overrun_s": t_bel - t_true,
                         "share": t_bel / t_true if t_true else None, "continuous": False})
    return {"rows": rows, "limit_c": lim, "t_true_c": t_true_c,
            "continuous_a": winding.current_for_c(motor, lim)}


def headroom_markdown(rep) -> str:
    lines = ["| current | estimate bias | believed winding | hold time granted | true hold time | overrun |",
             "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        if r["continuous"]:
            lines.append("| %.1f A | %+.1f K | %.1f C | holds for ever | holds for ever | none |" % (
                r["current_a"], r["bias_k"], r["t_believed_c"]))
            continue
        lines.append("| %.1f A | %+.1f K | %.1f C | %.1f s | %.1f s | %+.1f s |" % (
            r["current_a"], r["bias_k"], r["t_believed_c"], r["hold_s"], r["true_hold_s"],
            r["overrun_s"]))
    return "\n".join(lines)
