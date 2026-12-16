"""The switching cycle itself: the duty, the dead time, and the current crossing zero.

Every other model here applies the voltage the PI asked for. A leg cannot: it is on for a fraction of
the period, and around every transition both switches are off for the dead time, during which the
current freewheels through a diode and the leg sits at the rail the current is flowing away from.
At the average-value level that is a constant voltage, short by ``t_dead * fsw * vdc`` in the
direction opposing the current, and a PI integrator absorbs a constant in a few periods - which is
why the average model cannot say anything useful about a small current.

Here the period is integrated at a fine step instead, so the dead time is where it belongs, and the
answer at 50 mA is not the answer at 5 A. The motor is the same first-order R-L winding with a
constant back-EMF, the bridge is ideal apart from the dead time, and the diode drop is not modelled.
"""
import math

from . import loops


def sim_switching(motor, bandwidth_hz, i_ref, fsw=20000.0, dead_time_s=0.0, t_end=0.006,
                  substeps=200, wm=0.0, vmax=None, diode_drop_v=0.0):
    """One switching period at a time, with the dead time in the transitions.

    ``dead_time_s`` is split evenly between the two edges of the period, so a period is: dead, upper
    switch on for the duty, lower switch on, dead. During a dead interval the voltage is the rail the
    current is flowing away from - the diode that carries it clamps the leg there - which is what
    makes the dead time oppose the current rather than merely shorten the on-time.
    """
    Ts = 1.0 / fsw
    dt = Ts / substeps
    pi = loops.current_pi(motor, bandwidth_hz)
    Kp, Ki = pi["Kp"], pi["Ki"]
    vmax = motor["vmax"] if vmax is None else vmax
    bemf = motor["ke"] * wm
    dead = max(0.0, min(dead_time_s, 0.45 * Ts))
    half_dead = 0.5 * dead
    i = 0.0
    i_sample = 0.0
    integ = 0.0
    t = 0.0
    trace = []
    periods = int(round(t_end / Ts))
    settle_from = int(0.75 * periods)
    i_sum = 0.0
    i_n = 0
    i_min = math.inf
    i_max = -math.inf
    for period in range(periods):
        err = i_ref - i_sample
        v_cmd = Kp * err + integ
        v_sat = max(-vmax, min(vmax, v_cmd))
        # conditional integration: the integrator only runs while the command is inside the rail
        if v_cmd == v_sat or (err > 0) != (v_sat > 0):
            integ += Ki * err * Ts
        duty = max(0.0, min(1.0, (v_sat + vmax) / (2.0 * vmax)))
        on_start = half_dead
        on_end = half_dead + duty * (Ts - dead)
        i_mid = i
        for k in range(substeps):
            tp = k * dt
            if k == substeps // 2:
                i_mid = i
            if tp < half_dead or tp >= Ts - half_dead:
                # both off: the diode carries it, one drop past the rail it clamps to
                v = (-vmax - diode_drop_v) if i > 0 else (vmax + diode_drop_v)
            elif tp < on_end:
                v = vmax
            else:
                v = -vmax
            i += (v - motor["R"] * i - bemf) / motor["L"] * dt
            t += dt
            if period >= settle_from:
                i_sum += i
                i_n += 1
                i_min = min(i_min, i)
                i_max = max(i_max, i)
        i_sample = i_mid
        trace.append({"t": round(t, 7), "i": i, "u": integ})
    i_mean = i_sum / i_n if i_n else 0.0
    i_pp = (i_max - i_min) if i_n else 0.0
    peak = max(p["i"] for p in trace)
    t10 = next((p["t"] for p in trace if p["i"] >= 0.1 * i_ref), None)
    t90 = next((p["t"] for p in trace if p["i"] >= 0.9 * i_ref), None)
    return {"bandwidth_hz": bandwidth_hz, "i_ref": i_ref, "fsw": fsw,
            "dead_time_s": dead, "substeps": substeps, "vmax": vmax,
            "diode_drop_v": diode_drop_v,
            "current_mean_a": i_mean, "error_ma": 1000.0 * (i_mean - i_ref),
            "error_pct": 100.0 * (i_mean - i_ref) / i_ref if i_ref else 0.0,
            "ripple_pp_a": i_pp, "overshoot_pct": 100.0 * (peak - i_ref) / i_ref if i_ref else 0.0,
            "rise_s": (t90 - t10) if (t10 is not None and t90 is not None) else None,
            "dead_time_volts": dead * fsw * 2.0 * vmax,
            "trace": trace}


#: references to visit at standstill: the rating, and three small ones
REFERENCES = (5.0, 1.0, 0.2, 0.05)
#: dead times to visit, s
DEAD_TIMES = (0.0, 1e-6)
#: mechanical speeds to visit at the rated current, rad/s
SPEEDS = (0.0, 200.0, 400.0, 480.0)


def report(motor, bandwidth_hz=700.0, refs=REFERENCES, speeds=SPEEDS, fsw=20000.0,
           dead_time_s=1e-6, t_end=0.006, substeps=200, diode_drop_v=0.7):
    """Two sweeps: the reference at standstill, and the speed at the rated current."""
    small = []
    for ref in refs:
        a = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, t_end=t_end, substeps=substeps)
        b = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                          t_end=t_end, substeps=substeps)
        small.append({"i_ref": ref, "clean_a": a["current_mean_a"], "dead_a": b["current_mean_a"],
                      "change_ma": 1000.0 * (b["current_mean_a"] - a["current_mean_a"]),
                      "ripple_pp_a": b["ripple_pp_a"],
                      "error_pct": b["error_pct"]})
    speed = []
    for wm in speeds:
        a = sim_switching(motor, bandwidth_hz, refs[0], fsw=fsw, wm=wm, t_end=t_end,
                          substeps=substeps)
        b = sim_switching(motor, bandwidth_hz, refs[0], fsw=fsw, wm=wm, dead_time_s=dead_time_s,
                          t_end=t_end, substeps=substeps)
        speed.append({"wm": wm, "rpm": wm * 60.0 / (2.0 * math.pi), "bemf_v": motor["ke"] * wm,
                      "clean_a": a["current_mean_a"], "dead_a": b["current_mean_a"],
                      "change_ma": 1000.0 * (b["current_mean_a"] - a["current_mean_a"]),
                      "ripple_pp_a": b["ripple_pp_a"],
                      "duty": (motor["R"] * refs[0] + motor["ke"] * wm + motor["vmax"])
                              / (2.0 * motor["vmax"])})
    device = []
    for ref in refs:
        a = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                          t_end=t_end, substeps=substeps)
        b = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                          t_end=t_end, substeps=substeps, diode_drop_v=diode_drop_v)
        device.append({"i_ref": ref, "ideal_a": a["current_mean_a"], "drop_a": b["current_mean_a"],
                       "change_ma": 1000.0 * (b["current_mean_a"] - a["current_mean_a"])})
    for wm in speeds:
        if wm <= 0.0:
            continue
        a = sim_switching(motor, bandwidth_hz, refs[0], fsw=fsw, wm=wm, t_end=t_end,
                          substeps=substeps, dead_time_s=dead_time_s)
        b = sim_switching(motor, bandwidth_hz, refs[0], fsw=fsw, wm=wm, t_end=t_end,
                          substeps=substeps, dead_time_s=dead_time_s, diode_drop_v=diode_drop_v)
        device.append({"i_ref": refs[0], "wm": wm, "rpm": wm * 60.0 / (2.0 * math.pi),
                       "ideal_a": a["current_mean_a"], "drop_a": b["current_mean_a"],
                       "change_ma": 1000.0 * (b["current_mean_a"] - a["current_mean_a"])})
    return {"motor": motor.get("label", motor.get("name")), "bandwidth_hz": bandwidth_hz,
            "fsw": fsw, "dead_time_s": dead_time_s, "i_ref": refs[0], "vmax": motor["vmax"],
            "diode_drop_v": diode_drop_v, "device": device,
            "dead_time_volts": dead_time_s * fsw * 2.0 * motor["vmax"],
            "small": small, "speed": speed}


def to_markdown(rep):
    lines = ["| reference | settles without dead time | with %.1f us | change | ripple |"
             % (1e6 * rep["dead_time_s"]),
             "| --- | --- | --- | --- | --- |"]
    for r in rep["small"]:
        lines.append("| %.2f A | %.3f A | %.3f A | %+.0f mA | %.2f A |"
                     % (r["i_ref"], r["clean_a"], r["dead_a"], r["change_ma"], r["ripple_pp_a"]))
    lines.append("")
    lines.append("| speed | back-EMF | duty | settles without dead time | with %.1f us | change | "
                 "ripple |" % (1e6 * rep["dead_time_s"]))
    lines.append("| --- | --- | --- | --- | --- | --- | --- |")
    for r in rep["speed"]:
        lines.append("| %.0f rpm | %.2f V | %.2f | %.3f A | %.3f A | %+.0f mA | %.2f A |"
                     % (r["rpm"], r["bemf_v"], r["duty"], r["clean_a"], r["dead_a"],
                        r["change_ma"], r["ripple_pp_a"]))
    worst_small = max(rep["small"], key=lambda r: abs(r["change_ma"]))
    clipped = [r for r in rep["speed"] if r["duty"] > 1.0]
    free = [r for r in rep["speed"] if r["duty"] <= 1.0]
    lines.append("")
    lines.append(
        "First table: %.0f Hz current loop at standstill, %.1f us of dead time worth %.2f V against "
        "%.2f V of rail. It moves the settled current by %+.0f mA at the rating and %+.0f mA at "
        "%.2f A - nothing - because the loop has volts to spare and the integrator absorbs a "
        "constant voltage error within a few periods. That is what the average-value model said it "
        "would do, and at this operating point it was right. What the small references show is not "
        "dead time at all: the switching ripple is %.2f A peak to peak, so a 0.20 A reference is "
        "inside its own ripple and the loop cannot hold it, whatever the dead time is doing."
        % (rep["bandwidth_hz"], 1e6 * rep["dead_time_s"], rep["dead_time_volts"],
           2.0 * rep["vmax"],
           rep["small"][0]["change_ma"], rep["small"][-1]["change_ma"], rep["small"][-1]["i_ref"],
           rep["small"][-1]["ripple_pp_a"]))
    lines.append("")
    if clipped:
        c = clipped[0]
        lines.append(
            "Second table: the same %.1f A reference at speed. Up to %.0f rpm the loop still has "
            "headroom and the dead time is absorbed as before (%+.0f mA). From %.0f rpm the voltage "
            "the reference needs is past the rail - duty would have to be %.2f - so the command sits "
            "at the limit, the integrator can no longer absorb anything, and the same dead time "
            "shows up directly: %.3f A against %.3f A, %+.0f mA, at %.0f rpm. The dead time did not "
            "change; what changed is whether the loop had the volts to compensate it."
            % (rep["i_ref"], free[-1]["rpm"] if free else 0.0,
               free[-1]["change_ma"] if free else 0.0, c["rpm"], c["duty"], c["dead_a"],
               c["clean_a"], c["change_ma"], clipped[-1]["rpm"]))
    lines.append("")
    lines.append("| reference | speed | ideal bridge | with a %.1f V diode drop | change |"
                 % rep["diode_drop_v"])
    lines.append("| --- | --- | --- | --- | --- |")
    for r in rep["device"]:
        speed = "%.0f rpm" % r["rpm"] if "rpm" in r else "standstill"
        lines.append("| %.2f A | %s | %.3f A | %.3f A | %+.0f mA |"
                     % (r["i_ref"], speed, r["ideal_a"], r["drop_a"], r["change_ma"]))
    lines.append("")
    dev = [r for r in rep["device"] if "rpm" not in r]
    rail = [r for r in rep["device"] if "rpm" in r]
    lines.append(
        "Third table: the diode drop, which the model did not have. A real leg sits a diode drop past "
        "the rail while a diode carries it; here that is %.1f V. It is worth %+.0f mA at %.2f A and "
        "%+.0f mA at %.2f A, and %+.0f mA at the rail - small everywhere, because the drop only acts "
        "during the dead interval, which is %.1f us of a %.0f us period. So the device is not what "
        "limits this loop either: with headroom the integrator absorbs it like the dead time, and at "
        "the rail it is a tenth of what the dead time costs there."
        % (rep["diode_drop_v"], dev[0]["change_ma"], dev[0]["i_ref"], dev[-1]["change_ma"],
           dev[-1]["i_ref"], rail[-1]["change_ma"], 1e6 * rep["dead_time_s"],
           1e6 / rep["fsw"]))
    return "\n".join(lines)
