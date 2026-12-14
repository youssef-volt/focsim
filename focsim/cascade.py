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
