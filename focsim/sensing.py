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
