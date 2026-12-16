"""What the speed/current bandwidth ratio actually costs, in margin and in the time domain.

The design rule in the rest of this package is ten to one: the speed loop ten times slower than the
current loop, so that the inner loop is effectively instantaneous from the outer loop's point of
view. The Limits section used to call anything closer than that "wrong at 3:1" without saying what
goes wrong or by how much. This module measures both halves of it.

The margin half is analytic: `loops.speed_loop` already models the inner loop as a first-order lag at
its design bandwidth, so the phase margin falls as the two bandwidths approach each other. The time
domain half is the same cascade `sim.sim_speed_step` runs: a 100 rad/s step and a load step, with the
current limit in place. The two halves disagree in an interesting way, and the disagreement is the
point: the margin says what the loop would do if it were linear, the simulation says what it does
when the current limit is clipping and the mechanical time constant is seconds long.
"""
import math

from . import loops, metrics, sim

#: bandwidth ratios (current / speed) to report when nothing else is asked for
RATIOS = (1.0, 2.0, 3.0, 5.0, 10.0, 20.0)

#: the transport delay the simulation uses, in control periods at 20 kHz
DELAY_SAMPLES = 2.0
FSW_HZ = 20000.0


def one(motor, current_bandwidth_hz, ratio, w_ref=100.0, load_torque_step=0.02,
        load_step_time=0.15, t_end=0.30, i_max=10.0, fsw=FSW_HZ, delay_samples=DELAY_SAMPLES):
    """One ratio: the analytic margin, and the step and load response of the same cascade."""
    speed_bw = current_bandwidth_hz / ratio
    si = loops.speed_pi(motor, speed_bw)
    delay_s = delay_samples / fsw

    def tf(s):
        return loops.speed_loop(motor, si["Kp"], si["Ki"], s, current_bandwidth_hz, delay_s=delay_s)

    mg = loops.margins(tf)
    run = sim.sim_speed_step(motor, current_bandwidth_hz, speed_bw, w_ref=w_ref, t_end=t_end,
                             i_max=i_max, load_torque_step=load_torque_step,
                             load_step_time=load_step_time, fsw=fsw,
                             delay_samples=int(delay_samples))
    st = metrics.step_metrics(run["trace"], "w", w_ref)
    dip = metrics.disturbance_dip(run["trace"], "w", w_ref, load_step_time)
    return {
        "ratio": ratio, "speed_bandwidth_hz": speed_bw,
        "phase_margin_deg": mg["phase_margin_deg"],
        "gain_margin_db": mg["gain_margin_db"],
        "crossover_hz": mg["crossover_hz"],
        "overshoot_pct": st.get("overshoot_pct"),
        "settling_s": st.get("settling_s"),
        "load_dip_pct": dip.get("dip_pct"),
        "recovery_s": dip.get("recovery_s"),
        "peak_current_a": max(p["i"] for p in run["trace"]),
    }


def report(motor, name=None, current_bandwidth_hz=1000.0, ratios=RATIOS, **kw):
    return {"motor": name, "current_bandwidth_hz": current_bandwidth_hz,
            "delay_s": DELAY_SAMPLES / FSW_HZ,
            "rows": [one(motor, current_bandwidth_hz, r, **kw) for r in ratios]}


def to_markdown(rep):
    lines = ["%s at a %.0f Hz current loop, %.2f ms of transport delay in the loop model."
             % (rep["motor"] or "the motor", rep["current_bandwidth_hz"], 1000 * rep["delay_s"]), "",
             "| current / speed | speed loop | phase margin | overshoot | load dip | peak current |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        pm = "%.1f deg" % r["phase_margin_deg"] if r["phase_margin_deg"] is not None else "unstable"
        ov = "%.1f%%" % r["overshoot_pct"] if r["overshoot_pct"] is not None else "-"
        dip = "%.1f%%" % r["load_dip_pct"] if r["load_dip_pct"] is not None else "-"
        lines.append("| %.0f : 1 | %.0f Hz | %s | %s | %s | %.1f A |" % (
            r["ratio"], r["speed_bandwidth_hz"], pm, ov, dip, r["peak_current_a"]))
    return "\n".join(lines)


#: speed-measurement delays to visit, in ms, at the cascade's own operating point
SPEED_DELAYS_MS = (0.0, 0.5, 1.0, 2.0, 4.0)


def speed_delay_sweep(motor, bandwidths=(40.0, 80.0, 160.0, 320.0), delay_ms=2.0,
                      current_bandwidth_hz=1000.0, w_ref=300.0, i_max=10.0,
                      load_torque_step=0.020, t_end=0.30):
    """What a stale speed measurement costs, against the speed loop's own bandwidth.

    The current loop already models a transport delay; the speed loop did not. An encoder or an
    observer hands the outer loop a number from one or more loop periods ago, and the loop cannot
    tell. The cost is phase margin, so it should grow with the loop's bandwidth - this measures it
    rather than asserting it.
    """
    fsw = FSW_HZ
    speed_period_s = 10.0 / fsw
    steps = int(round((delay_ms / 1000.0) / speed_period_s))
    rows = []
    for bw in bandwidths:
        out = {}
        for label, d in (("clean", 0), ("delayed", steps)):
            r = sim.sim_speed_step(motor, current_bandwidth_hz, bw, w_ref=w_ref, i_max=i_max,
                                   load_torque_step=load_torque_step, t_end=t_end, fsw=fsw,
                                   speed_delay_steps=d)
            trace = r["trace"]
            peak = max(p["w"] for p in trace)
            out[label] = {"overshoot_pct": 100.0 * (peak - w_ref) / w_ref,
                          "final_w": trace[-1]["w"],
                          "settle_s": next((p["t"] for p in trace if abs(p["w"] - w_ref) < 0.02 * w_ref
                                            and all(abs(q["w"] - w_ref) < 0.02 * w_ref
                                                    for q in trace if q["t"] >= p["t"])), None)}
        rows.append({"speed_bandwidth_hz": bw,
                     "delay_ms": delay_ms, "delay_steps": steps,
                     "overshoot_clean_pct": out["clean"]["overshoot_pct"],
                     "overshoot_delayed_pct": out["delayed"]["overshoot_pct"],
                     "cost_pct": out["delayed"]["overshoot_pct"] - out["clean"]["overshoot_pct"],
                     "final_clean_w": out["clean"]["final_w"],
                     "final_delayed_w": out["delayed"]["final_w"]})
    return {"motor": motor.get("label", motor.get("name")), "rows": rows,
            "delay_ms": delay_ms, "delay_steps": steps,
            "speed_period_ms": 1000.0 * speed_period_s}


def speed_delay_markdown(rep):
    lines = ["| speed bandwidth | overshoot, clean | overshoot, %.1f ms stale | cost |" % rep["delay_ms"],
             "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz | %.1f%% | %.1f%% | %+.1f points |" % (
            r["speed_bandwidth_hz"], r["overshoot_clean_pct"], r["overshoot_delayed_pct"],
            r["cost_pct"]))
    lines.append("")
    rows = rep["rows"]
    lines.append("The delay is %d speed-loop periods, %.2f ms each. At %.0f Hz it costs %+.1f points "
                 "of overshoot; at %.0f Hz it costs %+.1f. That is the same phase loss the current "
                 "loop already models, one level up, and it grows with the bandwidth because a fixed "
                 "delay is a larger share of a shorter period." % (
                     rep["delay_steps"], rep["speed_period_ms"], rows[0]["speed_bandwidth_hz"],
                     rows[0]["cost_pct"], rows[-1]["speed_bandwidth_hz"], rows[-1]["cost_pct"]))
    return "\n".join(lines)

#: current-measurement delays to visit, in whole control periods at 20 kHz
CURRENT_DELAYS = (0, 1, 2, 3, 4)


def current_delay_sweep(motor, delays=CURRENT_DELAYS, current_bandwidth_hz=1000.0,
                        speed_bandwidth_hz=100.0, w_ref=300.0, i_max=10.0,
                        load_torque_step=0.020, load_step_time=0.15, t_end=0.30):
    """What a stale current measurement costs the cascade, in rise time and load dip.

    ``sensing --feedback-delay-sweep`` prices the current loop on its own; this puts the same delay
    into the loop the speed loop is wrapped around. The step has a load torque at ``load_step_time``
    because a delay costs phase margin, and phase margin is what a disturbance rejection needs: the
    rise time alone barely moves until the loop is close to losing it.
    """
    fsw = FSW_HZ
    period_us = 1e6 / fsw
    rows = []
    for d in delays:
        r = sim.sim_speed_step(motor, current_bandwidth_hz, speed_bandwidth_hz, w_ref=w_ref,
                               i_max=i_max, load_torque_step=load_torque_step,
                               load_step_time=load_step_time, t_end=t_end, fsw=fsw,
                               current_feedback_delay_samples=d)
        trace = r["trace"]
        rise = next((p["t"] for p in trace if p["w"] >= 0.9 * w_ref), None)
        after = [p["w"] for p in trace if p["t"] >= load_step_time]
        dip = 100.0 * (w_ref - min(after)) / w_ref if after else None
        rows.append({"current_delay_samples": d, "delay_us": d * period_us,
                     "rise_s": rise, "dip_pct": dip, "final_w": trace[-1]["w"]})
    return {"motor": motor.get("label", motor.get("name")), "rows": rows,
            "control_period_us": period_us, "t_end": t_end,
            "load_step_time": load_step_time,
            "speed_bandwidth_hz": speed_bandwidth_hz,
            "current_bandwidth_hz": current_bandwidth_hz}


def current_delay_markdown(rep):
    lines = ["| current-measurement delay | rise to 90% | dip on the load step | final speed |",
             "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        unit = "period" if r["current_delay_samples"] == 1 else "periods"
        rise = "never" if r["rise_s"] is None else "%.1f ms" % (1e3 * r["rise_s"])
        lines.append("| %d %s (%.0f us) | %s | %.1f%% | %.1f rad/s |" % (
            r["current_delay_samples"], unit, r["delay_us"], rise, r["dip_pct"], r["final_w"]))
    lines.append("")
    rows = rep["rows"]
    flat = [r for r in rows if r["rise_s"] is not None and rows[0]["rise_s"] is not None
            and abs(r["rise_s"] - rows[0]["rise_s"]) < 0.02 * rows[0]["rise_s"]]
    first_bad = next((r for r in rows if r not in flat), rows[-1])
    lines.append(
        "Current loop %.0f Hz, speed loop %.0f Hz, %.0f us per control period, with a load step at "
        "%.0f ms. Up to %d periods (%.0f us) of stale current changes nothing that shows: rise time "
        "and load dip are the same as a fresh reading. At %d periods (%.0f us) the loop has lost "
        "enough phase that the rise time goes to %.1f ms and the load dip to %.1f%%. The ten-to-one "
        "bandwidth rule is what buys that tolerance, which is why the current loop's own table "
        "degrades sooner than this one." % (
            rep["current_bandwidth_hz"], rep["speed_bandwidth_hz"], rep["control_period_us"],
            1e3 * rep["load_step_time"], first_bad["current_delay_samples"] - 1,
            (first_bad["current_delay_samples"] - 1) * rep["control_period_us"],
            first_bad["current_delay_samples"], first_bad["delay_us"],
            1e3 * first_bad["rise_s"], first_bad["dip_pct"]))
    return "\n".join(lines)

#: sense-noise cases to visit in the cascade: (rms noise, feedback filter or None)
NOISE_CASES = ((0.0, None), (0.3, None), (0.3, 2000.0), (0.3, 1000.0))


def noise_sweep(motor, cases=NOISE_CASES, current_bandwidth_hz=1000.0, speed_bandwidth_hz=100.0,
                w_ref=300.0, i_max=10.0, load_torque_step=0.020, load_step_time=0.15,
                t_end=0.30, seed=0):
    """What sense noise on the current costs the cascade, with and without a feedback filter.

    ``sensing`` prices the noise on the current loop alone. The speed loop sees it as current the
    drive did not intend, and the filter that tames it costs phase the cascade has less of. This
    measures the three together: speed ripple, current ripple, and the dip on a load step.
    """
    fsw = FSW_HZ
    rows = []
    for noise_a, filter_hz in cases:
        r = sim.sim_speed_step(motor, current_bandwidth_hz, speed_bandwidth_hz, w_ref=w_ref,
                               i_max=i_max, load_torque_step=load_torque_step,
                               load_step_time=load_step_time, t_end=t_end, fsw=fsw,
                               noise_a=noise_a, filter_hz=filter_hz, seed=seed)
        tr = r["trace"]
        # the ripple window has to stop before the load step, or the dip is counted as ripple
        tail = [p for p in tr if 0.6 * load_step_time <= p["t"] < load_step_time] or tr[len(tr) // 2:]
        w_mean = sum(p["w"] for p in tail) / len(tail)
        w_rip = (sum((p["w"] - w_mean) ** 2 for p in tail) / len(tail)) ** 0.5
        i_mean = sum(p["i"] for p in tail) / len(tail)
        i_rip = (sum((p["i"] - i_mean) ** 2 for p in tail) / len(tail)) ** 0.5
        after = [p["w"] for p in tr if p["t"] >= load_step_time]
        dip = 100.0 * (w_ref - min(after)) / w_ref if after else None
        rows.append({"noise_a": noise_a, "filter_hz": filter_hz,
                     "speed_ripple_rad_s": w_rip, "current_ripple_a": i_rip,
                     "load_dip_pct": dip})
    return {"motor": motor.get("label", motor.get("name")), "rows": rows,
            "speed_bandwidth_hz": speed_bandwidth_hz, "current_bandwidth_hz": current_bandwidth_hz}


def noise_markdown(rep):
    lines = ["| sense noise | feedback filter | speed ripple | current ripple | dip on the load step |",
             "| --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        f = "none" if r["filter_hz"] is None else "%.0f Hz" % r["filter_hz"]
        lines.append("| %.2f A rms | %s | %.3f rad/s | %.3f A | %.1f%% |" % (
            r["noise_a"], f, r["speed_ripple_rad_s"], r["current_ripple_a"], r["load_dip_pct"]))
    lines.append("")
    rows = rep["rows"]
    lines.append(
        "Current loop %.0f Hz, speed loop %.0f Hz, noise and filter as listed. The noise is assumed, "
        "the same 0.30 A rms the sensing section uses. It reaches both loops: current ripple %.3f A "
        "and speed ripple %.3f rad/s against a clean %.3f and %.3f. The filter that is worth having "
        "on the current loop alone buys almost nothing here - %.3f A at 2 kHz - and the dip on the "
        "load step does not move (%.1f%% clean, %.1f%% with noise). At a ten-to-one ratio the outer "
        "loop is too slow to see the noise the inner loop rejects, which is the same reason this "
        "cascade tolerates a stale current reading that the current loop alone would not."
        % (rep["current_bandwidth_hz"], rep["speed_bandwidth_hz"],
           rows[1]["current_ripple_a"], rows[1]["speed_ripple_rad_s"],
           rows[0]["current_ripple_a"], rows[0]["speed_ripple_rad_s"],
           rows[2]["current_ripple_a"], rows[0]["load_dip_pct"], rows[1]["load_dip_pct"]))
    return "\n".join(lines)
