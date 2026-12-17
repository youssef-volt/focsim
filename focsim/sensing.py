"""What the current sensor costs: noise on the measurement, and the filter that pays for it.

The rest of the package simulates a clean current. A real drive measures it through a shunt or
an observer, and that measurement has noise on it. The controller cannot tell the noise from the
signal, so it amplifies both: the current ripples, and the answer of every real implementation is
a low-pass on the feedback.

That filter is not free. It adds phase inside the loop, and the phase margin this package reports
is spent on the transport delay already. This module measures both halves of the trade at once,
because the honest question is not "does the filter help" but "how much margin does it cost for
how much ripple".

The noise level is **assumed**, not measured: 0.3 A rms, roughly 3% of a 10 A range, which is
plausible for a shunt amplifier and is not a number from any part in this repository.
"""
import textwrap

from . import loops, metrics, sim

#: assumed rms current-sense noise, A
NOISE_A = 0.3

#: filter corner frequencies to sweep, Hz; None is no filter at all
FILTERS = (None, 5000.0, 3000.0, 2000.0, 1000.0, 500.0)


def ripple_a(trace, tail_fraction=0.25):
    """RMS deviation of the current from its own tail mean: what the noise does to the waveform."""
    vals = [p["i"] for p in trace]
    if not vals:
        return 0.0
    tail = vals[max(0, int(len(vals) * (1.0 - tail_fraction))):]
    mean = sum(tail) / len(tail)
    return (sum((v - mean) ** 2 for v in tail) / len(tail)) ** 0.5


def one(motor, bandwidth_hz, filter_hz=None, noise_a=NOISE_A, fsw=20000.0, delay_samples=2,
        i_ref=5.0, t_end=0.006, seed=0):
    """One design, simulated with noise, plus the phase margin the frequency domain gives it."""
    pi = loops.current_pi(motor, bandwidth_hz)
    ts = 1.0 / fsw
    mg = loops.margins(lambda s: loops.current_loop(motor, pi["Kp"], pi["Ki"], s,
                                                    delay_s=delay_samples * ts,
                                                    filter_hz=filter_hz))
    res = sim.sim_current_step(motor, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                              delay_samples=delay_samples, noise_a=noise_a,
                              filter_hz=filter_hz, seed=seed)
    mt = metrics.step_metrics(res["trace"], "i", i_ref)
    return {"filter_hz": filter_hz, "phase_margin_deg": mg.get("phase_margin_deg"),
            "overshoot_pct": mt.get("overshoot_pct"), "settling_s": mt.get("settling_s"),
            "ripple_a": ripple_a(res["trace"]), "trace": res["trace"]}


def table(motor, bandwidth_hz=700.0, noise_a=NOISE_A, filters=FILTERS, **kw):
    return [one(motor, bandwidth_hz, f, noise_a, **kw) for f in filters]


def report(motor, name=None, bandwidth_hz=700.0, noise_a=NOISE_A, filters=FILTERS, **kw):
    rows = table(motor, bandwidth_hz, noise_a, filters, **kw)
    return {"motor": name, "bandwidth_hz": bandwidth_hz, "noise_a": noise_a, "rows": rows}


def to_markdown(rep):
    lines = ["Sense noise %.2f A rms (assumed), %s at %.0f Hz, two control periods of delay."
             % (rep["noise_a"], rep["motor"] or "the motor", rep["bandwidth_hz"]), "",
             "| feedback filter | phase margin | overshoot | current ripple |",
             "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        f = "none" if r["filter_hz"] is None else "%.0f Hz" % r["filter_hz"]
        pm = "%.1f deg" % r["phase_margin_deg"] if r["phase_margin_deg"] is not None else "unstable"
        ov = "%.1f%%" % r["overshoot_pct"] if r["overshoot_pct"] is not None else "-"
        lines.append("| %s | %s | %s | %.3f A |" % (f, pm, ov, r["ripple_a"]))
    return "\n".join(lines)

#: measurement delays to sweep, in whole control periods
FEEDBACK_DELAYS = (0, 1, 2, 3, 4)


#: noise levels to sweep, A rms. NOISE_A is an assumed number, not one from a part, so the question
#: is not what the ripple is at 0.3 A but whether the recommendation depends on that guess.
NOISE_SWEEP = (0.1, 0.2, 0.3, 0.6, 1.0)

#: the filters the sweep compares: none, and the two the section recommends between
NOISE_SWEEP_FILTERS = (None, 2000.0, 1000.0)


def noise_sweep(motor, bandwidth_hz=700.0, noises=NOISE_SWEEP, filters=NOISE_SWEEP_FILTERS,
                t_end=0.03, **kw):
    """The same design at five assumed noise levels, to see what the assumption is worth.

    `NOISE_A` is assumed, so every absolute ripple number in this module is only as good as that
    guess. What a reader actually takes away is a ranking - which filter to fit - and a ranking can
    survive the guess even when the numbers do not. This measures both: the ripple at each level, and
    whether the order of the filters changes with it.
    """
    # 30 ms rather than the 6 ms the single-level report uses: the ripple is an rms over the tail of
    # the run, and 6 ms is 30 switching periods, which is not enough samples to separate two filters
    # that differ by a few percent. At 6 ms the order of the filters below changes with the noise
    # draw; at 30 ms it does not, on either motor, at any level.
    rows = []
    for i, n in enumerate(noises):
        # an independent draw per level: with one seed scaled by the noise, the ratio below is
        # exactly constant by construction and the table could not show sampling scatter
        kw_seed = dict(kw)
        kw_seed.setdefault("seed", 0)
        kw_seed["seed"] += i
        cells = []
        for f in filters:
            r = one(motor, bandwidth_hz, f, noise_a=n, t_end=t_end, **kw_seed)
            cells.append({"filter_hz": f, "ripple_a": r["ripple_a"],
                          "phase_margin_deg": r["phase_margin_deg"]})
        ranked = sorted((c for c in cells if c["ripple_a"] is not None),
                        key=lambda c: c["ripple_a"])
        rows.append({"noise_a": n, "seed": kw_seed["seed"], "cells": cells,
                     "best_filter_hz": ranked[0]["filter_hz"] if ranked else None,
                     "order": [c["filter_hz"] for c in ranked]})
    return {"motor": getattr(motor, "name", None), "bandwidth_hz": bandwidth_hz,
            "rows": rows, "filters": list(filters)}


def noise_sweep_markdown(rep, motor_name=None):
    """The sweep as a table: one row per assumed noise level, one column per filter."""
    filters = rep["filters"]
    head = textwrap.fill(
        "Sense noise assumed at %s A rms, %s at %.0f Hz, %d Hz switching, two control periods of "
        "delay. The design is the same in every row and each row is a different noise draw, so the "
        "ratio column is the one to read: it is what a wrong guess about the noise level would and "
        "would not move."
        % (", ".join("%.1f" % r["noise_a"] for r in rep["rows"]), motor_name or "the motor",
           rep["bandwidth_hz"], 20000.0), width=100)
    lines = [head, "",
             "| noise (A rms) | " + " | ".join("none" if f is None else "%.0f Hz" % f
                                               for f in filters) + " | ripple / noise | order |",
             "| --- | " + " | ".join("---" for _ in filters) + " | --- | --- |"]
    for r in rep["rows"]:
        cells = []
        for c in r["cells"]:
            cells.append("%.3f A" % c["ripple_a"] if c["ripple_a"] is not None else "-")
        unfiltered = r["cells"][0]["ripple_a"]
        ratio = "%.3f" % (unfiltered / r["noise_a"]) if r["noise_a"] else "-"
        order = " < ".join("none" if f is None else "%.0f" % f for f in r["order"])
        lines.append("| %.1f | %s | %s | %s |" % (r["noise_a"], " | ".join(cells), ratio, order))
    return "\n".join(lines)


def feedback_delay_one(motor, bandwidth_hz, feedback_delay_samples, fsw=20000.0,
                       delay_samples=2, i_ref=5.0, t_end=0.012):
    """One design, with the current the controller reads that many control periods old.

    The margins are computed with the *total* loop delay, because a delay in the measurement path
    and the same delay in the voltage path put the same phase into the loop gain: the characteristic
    equation is 1 + C(s) P(s) e^(-s Td) either way. So the analytic column is a prediction, and the
    simulated overshoot is the check on it.
    """
    pi = loops.current_pi(motor, bandwidth_hz)
    ts = 1.0 / fsw
    total = delay_samples + feedback_delay_samples
    mg = loops.margins(lambda s: loops.current_loop(motor, pi["Kp"], pi["Ki"], s,
                                                    delay_s=total * ts))
    res = sim.sim_current_step(motor, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                              delay_samples=delay_samples, noise_a=0.0,
                              feedback_delay_samples=feedback_delay_samples)
    mt = metrics.step_metrics(res["trace"], "i", i_ref)
    return {"feedback_delay_samples": feedback_delay_samples,
            "delay_us": 1e6 * feedback_delay_samples * ts,
            "total_delay_samples": total,
            "phase_margin_deg": mg.get("phase_margin_deg"),
            "overshoot_pct": mt.get("overshoot_pct"), "settling_s": mt.get("settling_s"),
            "trace": res["trace"]}


def feedback_delay_table(motor, bandwidth_hz=700.0, delays=FEEDBACK_DELAYS, **kw):
    return [feedback_delay_one(motor, bandwidth_hz, d, **kw) for d in delays]


def feedback_delay_markdown(rows, motor_name=None, bandwidth_hz=700.0, delay_samples=2,
                            t_end=0.012):
    head = ("A current measurement that is late by n control periods, %s at %.0f Hz, %.1f us per "
            "period. Two periods of voltage delay are in every row, so the total is n+%d."
            % (motor_name or "the motor", bandwidth_hz, 50.0, delay_samples))
    lines = [head, "",
             "| measurement delay | total loop delay | phase margin | overshoot | settling |",
             "| --- | --- | --- | --- | --- |"]
    for r in rows:
        pm = "%.1f deg" % r["phase_margin_deg"] if r["phase_margin_deg"] is not None else "unstable"
        ov = "%.1f%%" % r["overshoot_pct"] if r["overshoot_pct"] is not None else "-"
        if r["settling_s"] is None:
            st = "-"
        elif r["settling_s"] >= 0.999 * t_end:
            st = "not within %.0f ms" % (1e3 * t_end)     # still ringing at the end of the window
        else:
            st = "%.2f ms" % (1e3 * r["settling_s"])
        unit = "period" if r["feedback_delay_samples"] == 1 else "periods"
        lines.append("| %d %s (%.0f us) | %d periods | %s | %s | %s |"
                     % (r["feedback_delay_samples"], unit, r["delay_us"],
                        r["total_delay_samples"], pm, ov, st))
    return "\n".join(lines)
