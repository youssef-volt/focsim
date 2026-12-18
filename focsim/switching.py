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
import textwrap

from . import loops


def sim_switching(motor, bandwidth_hz, i_ref, fsw=20000.0, dead_time_s=0.0, t_end=0.006,
                  substeps=200, wm=0.0, vmax=None, diode_drop_v=0.0,
                  diode_blocks_reverse=True, sample_phase=0.5, blanking_s=0.0, rds_on_ohm=0.0,
                  sense_tau_s=0.0):
    """One switching period at a time, with the dead time in the transitions.

    ``dead_time_s`` is split evenly between the two edges of the period, so a period is: dead, upper
    switch on for the duty, lower switch on, dead. During a dead interval the voltage is the rail the
    current is flowing away from - the diode that carries it clamps the leg there - which is what
    makes the dead time oppose the current rather than merely shorten the on-time.

    ``sample_phase`` is where in the on-time the current is measured, as a fraction of the on
    interval: 0.5 is the middle, which is the textbook place because it sits at the mean of a
    triangular ripple. A drive that samples at the counter zero instead measures at 0.0, and one
    that samples just before the edge measures near 1.0; the loop closes on whatever it measured, so
    the phase is a bias the loop cannot see.

    ``blanking_s`` is the window after a switching edge in which the current cannot be measured:
    the amplifier is still ringing from the transition, so the converter's ADC ignores it. The sample
    is therefore taken at whichever is later, the instant ``sample_phase`` asks for or the end of the
    blanking window. That is the whole reason a drive samples in the middle of the on-time instead of
    at the edge - and this model can now price the difference.

    ``sense_tau_s`` is a first-order filter on the current the loop sees, the way a sense amplifier or
    an anti-alias filter behaves: the measured current chases the real one with that time constant and
    the loop closes on the measured one. Zero is the unfiltered sample every earlier number used. A
    filter inside the loop adds phase lag at the crossover, so the interesting question is not whether
    it changes the settled current but at what bandwidth it stops settling.

    ``diode_blocks_reverse`` is the diode's one-way conduction: while both switches are off, the
    current freewheels through a diode until it reaches zero and then stops, because the diode that
    was carrying it cannot conduct the other way and the leg floats. Without it the freewheel
    interval keeps integrating through zero and the model lets a small reference settle at a
    negative current the hardware could not produce. It is on by default; turning it off reproduces
    the earlier model. The limit of the clamp is that it assumes the back-EMF is below the rail,
    which is where this motor operates: past that the real leg would conduct the other way.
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
    i_filt = 0.0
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
        sample_t = on_start + sample_phase * (on_end - on_start)
        sample_blanked = False
        if blanking_s > 0.0 and sample_t < on_start + blanking_s:
            sample_t = on_start + blanking_s
            sample_blanked = True
        sample_next = True
        for k in range(substeps):
            tp = k * dt
            if sample_next and tp >= sample_t:
                i_mid = i if sense_tau_s <= 0.0 else i_filt
                sample_next = False
            freewheel = tp < half_dead or tp >= Ts - half_dead
            if freewheel:
                # both off: the diode carries it, one drop past the rail it clamps to
                v = (-vmax - diode_drop_v) if i > 0 else (vmax + diode_drop_v)
            elif tp < on_end:
                # the conducting switch is a resistance, not a short: the voltage it delivers is the
                # rail less the drop the current puts across it
                v = vmax - i * rds_on_ohm
            else:
                v = -vmax
            i_next = i + (v - motor["R"] * i - bemf) / motor["L"] * dt
            if freewheel and diode_blocks_reverse and i * i_next < 0.0:
                # the diode that was carrying the current stops at zero and the leg floats
                i_next = 0.0
            i = i_next
            t += dt
            if sense_tau_s > 0.0:
                i_filt += (i - i_filt) * min(1.0, dt / sense_tau_s)
            else:
                i_filt = i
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
            "diode_blocks_reverse": diode_blocks_reverse, "sample_phase": sample_phase,
            "blanking_s": blanking_s, "sample_blanked": sample_blanked, "sense_tau_s": sense_tau_s,
            "sample_t_s": sample_t,
            "dead_time_s": dead, "substeps": substeps, "vmax": vmax,
            "diode_drop_v": diode_drop_v, "rds_on_ohm": rds_on_ohm,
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
#: where in the on-time the current is measured, as a fraction of the on interval
SAMPLE_PHASES = (0.0, 0.25, 0.5, 0.75, 1.0)
#: blanking windows to visit, s: the time after an edge in which the current cannot be measured
BLANKING_TIMES = (0.0, 1e-6, 2e-6, 5e-6)
#: sense-filter time constants to visit, s
SENSE_TAUS = (0.0, 20e-6, 50e-6, 100e-6, 200e-6)
#: loop bandwidths at which the filter is compared with the loop that ignores it
FILTER_BANDWIDTHS = (700.0, 1500.0, 3000.0)


def rds_case(motor, i_ref=5.0, vmax=4.0, values=(0.0, 0.02, 0.05), fsw=20000.0,
             dead_time_s=1e-6, t_end=0.006):
    """What the switches' own resistance costs once the loop runs out of volts.

    With volts to spare a PI loop absorbs a conduction drop, the same way it absorbs the dead time.
    At the rail it cannot: the leg is on for the whole period, so the current settles where the rail
    puts it, ``vmax / (R + rds)``, and the shortfall against a loop with ideal switches is
    ``vmax * rds / (R * (R + rds))``. This measures both and prints the closed form beside the run.
    """
    rows = []
    base = None
    for rds in values:
        out = sim_switching(motor, 700.0, i_ref, fsw=fsw, dead_time_s=dead_time_s, t_end=t_end,
                            vmax=vmax, rds_on_ohm=rds)
        if base is None:
            base = out["current_mean_a"]
        predicted = vmax * rds / (motor["R"] * (motor["R"] + rds)) if rds else 0.0
        rows.append({"rds_on_ohm": rds, "current_mean_a": out["current_mean_a"],
                     "shortfall_ma": 1000.0 * (base - out["current_mean_a"]),
                     "predicted_shortfall_ma": 1000.0 * predicted,
                     "settled_at_rail_a": vmax / (motor["R"] + rds)})
    return {"i_ref": i_ref, "vmax": vmax, "r_ohm": motor["R"], "rows": rows}


def rds_markdown(rep):
    lines = ["| switch resistance | settled current | shortfall against ideal switches |"
             " closed form |",
             "| ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.0f mOhm | %.3f A | %.0f mA | %.0f mA |" % (
            1000.0 * r["rds_on_ohm"], r["current_mean_a"], r["shortfall_ma"],
            r["predicted_shortfall_ma"]))
    return "\n".join(lines)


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
    sample = []
    for ref in refs:
        for ph in SAMPLE_PHASES:
            r = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                              t_end=t_end, substeps=substeps, sample_phase=ph)
            sample.append({"i_ref": ref, "phase": ph, "settled_a": r["current_mean_a"],
                           "error_ma": 1000.0 * (r["current_mean_a"] - ref),
                           "ripple_pp_a": r["ripple_pp_a"]})
    reverse = []
    for ref in refs:
        a = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                          t_end=t_end, substeps=substeps, diode_blocks_reverse=False)
        b = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                          t_end=t_end, substeps=substeps)
        reverse.append({"i_ref": ref, "free_a": a["current_mean_a"], "blocked_a": b["current_mean_a"],
                        "change_ma": 1000.0 * (b["current_mean_a"] - a["current_mean_a"])})
    blanking = []
    for ref in (refs[0], refs[-1]):
        for ph in (0.0, 0.5):
            for tb in BLANKING_TIMES:
                r = sim_switching(motor, bandwidth_hz, ref, fsw=fsw, dead_time_s=dead_time_s,
                                  t_end=t_end, substeps=substeps, sample_phase=ph, blanking_s=tb)
                blanking.append({"i_ref": ref, "phase": ph, "blanking_s": tb,
                                 "settled_a": r["current_mean_a"],
                                 "error_ma": 1000.0 * (r["current_mean_a"] - ref),
                                 "sample_t_s": r["sample_t_s"],
                                 "sample_blanked": r["sample_blanked"]})
    filt = []
    for bw in FILTER_BANDWIDTHS:
        for tau in SENSE_TAUS:
            r = sim_switching(motor, bw, refs[0], fsw=fsw, dead_time_s=dead_time_s,
                              t_end=t_end, substeps=substeps, sense_tau_s=tau)
            filt.append({"bandwidth_hz": bw, "sense_tau_s": tau,
                         "settled_a": r["current_mean_a"], "ripple_pp_a": r["ripple_pp_a"],
                         "error_ma": r["error_ma"]})
    return {"motor": motor.get("label", motor.get("name")), "bandwidth_hz": bandwidth_hz,
            "filter": filt,
            "sample_phase": 0.5, "reverse": reverse, "sample": sample, "blanking": blanking,
            "fsw": fsw, "dead_time_s": dead_time_s, "i_ref": refs[0], "vmax": motor["vmax"],
            "diode_drop_v": diode_drop_v, "device": device,
            "dead_time_volts": dead_time_s * fsw * 2.0 * motor["vmax"],
            "small": small, "speed": speed}


def _signed_ma(v):
    """A change of zero is "0 mA", not "-0 mA"."""
    text = "%+.0f" % v
    return "0" if text in ("+0", "-0") else text


def to_markdown(rep):
    lines = ["| reference | settles without dead time | with %.1f us | change | ripple |"
             % (1e6 * rep["dead_time_s"]),
             "| --- | --- | --- | --- | --- |"]
    for r in rep["small"]:
        lines.append("| %.2f A | %.3f A | %.3f A | %s mA | %.2f A |"
                     % (r["i_ref"], r["clean_a"], r["dead_a"], _signed_ma(r["change_ma"]),
                        r["ripple_pp_a"]))
    lines.append("")
    lines.append("| speed | back-EMF | duty | settles without dead time | with %.1f us | change | "
                 "ripple |" % (1e6 * rep["dead_time_s"]))
    lines.append("| --- | --- | --- | --- | --- | --- | --- |")
    for r in rep["speed"]:
        lines.append("| %.0f rpm | %.2f V | %.2f | %.3f A | %.3f A | %s mA | %.2f A |"
                     % (r["rpm"], r["bemf_v"], r["duty"], r["clean_a"], r["dead_a"],
                        _signed_ma(r["change_ma"]), r["ripple_pp_a"]))
    worst_small = max(rep["small"], key=lambda r: abs(r["change_ma"]))
    clipped = [r for r in rep["speed"] if r["duty"] > 1.0]
    free = [r for r in rep["speed"] if r["duty"] <= 1.0]
    lines.append("")
    lines.append(textwrap.fill(
        "First table: %.0f Hz current loop at standstill, %.1f us of dead time worth %.2f V against "
        "%.2f V of rail. It moves the settled current by %s mA at the rating and %s mA at "
        "%.2f A - nothing - because the loop has volts to spare and the integrator absorbs a "
        "constant voltage error within a few periods. That is what the average-value model said it "
        "would do, and at this operating point it was right. What the small references show is not "
        "dead time at all: the switching ripple is %.2f A peak to peak, so a 0.20 A reference is "
        "inside its own ripple and the loop cannot hold it, whatever the dead time is doing."
        % (rep["bandwidth_hz"], 1e6 * rep["dead_time_s"], rep["dead_time_volts"],
           2.0 * rep["vmax"],
           _signed_ma(rep["small"][0]["change_ma"]), _signed_ma(rep["small"][-1]["change_ma"]),
           rep["small"][-1]["i_ref"],
           rep["small"][-1]["ripple_pp_a"]), width=92))
    lines.append("")
    if clipped:
        c = clipped[0]
        lines.append(textwrap.fill(
            "Second table: the same %.1f A reference at speed. Up to %.0f rpm the loop still has "
            "headroom and the dead time is absorbed as before (%+.0f mA). From %.0f rpm the voltage "
            "the reference needs is past the rail - duty would have to be %.2f - so the command sits "
            "at the limit, the integrator can no longer absorb anything, and the same dead time "
            "shows up directly: %.3f A against %.3f A, %+.0f mA, at %.0f rpm. The dead time did not "
            "change; what changed is whether the loop had the volts to compensate it."
            % (rep["i_ref"], free[-1]["rpm"] if free else 0.0,
               free[-1]["change_ma"] if free else 0.0, c["rpm"], c["duty"], c["dead_a"],
               c["clean_a"], c["change_ma"], clipped[-1]["rpm"]), width=92))
    lines.append("")
    lines.append("| reference | speed | ideal bridge | with a %.1f V diode drop | change |"
                 % rep["diode_drop_v"])
    lines.append("| --- | --- | --- | --- | --- |")
    for r in rep["device"]:
        speed = "%.0f rpm" % r["rpm"] if "rpm" in r else "standstill"
        lines.append("| %.2f A | %s | %.3f A | %.3f A | %s mA |"
                     % (r["i_ref"], speed, r["ideal_a"], r["drop_a"], _signed_ma(r["change_ma"])))
    lines.append("")
    dev = [r for r in rep["device"] if "rpm" not in r]
    rail = [r for r in rep["device"] if "rpm" in r]
    lines.append(textwrap.fill(
        "Third table: the diode drop, which the model did not have. A real leg sits a diode drop past "
        "the rail while a diode carries it; here that is %.1f V. It is worth %s mA at %.2f A and "
        "%s mA at %.2f A, and %s mA at the rail - small everywhere, because the drop only acts "
        "during the dead interval, which is %.1f us of a %.0f us period. So the device is not what "
        "limits this loop either: with headroom the integrator absorbs it like the dead time, and at "
        "the rail it is a tenth of what the dead time costs there."
        % (rep["diode_drop_v"], _signed_ma(dev[0]["change_ma"]), dev[0]["i_ref"],
           _signed_ma(dev[-1]["change_ma"]),
           dev[-1]["i_ref"], _signed_ma(rail[-1]["change_ma"]), 1e6 * rep["dead_time_s"],
           1e6 / rep["fsw"]), width=92))
    lines.append("")
    lines.append("| reference | %s |" % " | ".join("phase %.2f" % p for p in SAMPLE_PHASES))
    lines.append("| --- | %s |" % " | ".join("---" for _ in SAMPLE_PHASES))
    for ref in sorted({r["i_ref"] for r in rep["sample"]}, reverse=True):
        row = [r for r in rep["sample"] if r["i_ref"] == ref]
        lines.append("| %.2f A | %s |" % (ref, " | ".join("%.3f A" % r["settled_a"] for r in row)))
    top = [r for r in rep["sample"] if r["i_ref"] == rep["i_ref"]]
    mid = [r for r in top if r["phase"] == 0.0][0]
    last = [r for r in top if r["phase"] == 1.0][0]
    centre = [r for r in top if r["phase"] == 0.5][0]
    low = min(r["i_ref"] for r in rep["sample"])
    low_row = [r for r in rep["sample"] if r["i_ref"] == low]
    low_start = [r for r in low_row if r["phase"] == 0.0][0]
    low_end = [r for r in low_row if r["phase"] == 1.0][0]
    lines.append("")
    lines.append(textwrap.fill(
        "Fourth table: where in the on-time the current is measured, which the loop cannot see. The "
        "ripple is a triangle, so its mean is at the middle of the on interval and a sample there is "
        "the honest one: %.3f A for a %.2f A reference, %+.0f mA. Sample at the start of the on "
        "interval - where a drive that reads the counter zero lands - and the same loop settles at "
        "%.3f A, %+.0f mA; at the end, %.3f A, %+.0f mA. The bias is about half the ripple and it "
        "changes sign, so it is not a gain error a tuning exercise could remove. At %.2f A the two "
        "ends of the interval are %.3f A and %.3f A, which is the whole reference and then some: the "
        "measurement instant decides whether that reference is held at all."
        % (centre["settled_a"], rep["i_ref"], centre["error_ma"], mid["settled_a"], mid["error_ma"],
           last["settled_a"], last["error_ma"], low, low_start["settled_a"],
           low_end["settled_a"]), width=92))
    lines.append("")
    lines.append("| reference | current free to reverse | diode stops it at zero | change |")
    lines.append("| --- | --- | --- | --- |")
    for r in rep["reverse"]:
        lines.append("| %.2f A | %.3f A | %.3f A | %s mA |"
                     % (r["i_ref"], r["free_a"], r["blocked_a"], _signed_ma(r["change_ma"])))
    rev = rep["reverse"]
    worst = max(rev, key=lambda r: abs(r["change_ma"]))
    lines.append("")
    lines.append(textwrap.fill(
        "Fifth table: the diode's one-way conduction. While both switches are off the current "
        "freewheels until it reaches zero and then stops, because the diode carrying it cannot "
        "conduct the other way. It is worth %+.0f mA at %.2f A and no more than %+.0f mA anywhere in "
        "the sweep: the freewheel window is %.1f us of a %.0f us period, and a current that crosses "
        "zero inside it has the rest of the on-time to be driven back. So the device is not the "
        "reason a small reference cannot be held either; the measurement instant and the ripple are."
        % (rev[0]["change_ma"], rev[0]["i_ref"], worst["change_ma"],
           1e6 * rep["dead_time_s"], 1e6 / rep["fsw"]), width=92))
    lines.append("")
    lines.append("| reference | sample at | %s |" % " | ".join(
        "%.0f us blanking" % (1e6 * t) for t in BLANKING_TIMES))
    lines.append("| --- | --- | %s |" % " | ".join("---" for _ in BLANKING_TIMES))
    for ref in sorted({r["i_ref"] for r in rep["blanking"]}, reverse=True):
        for ph in (0.0, 0.5):
            row = [r for r in rep["blanking"] if r["i_ref"] == ref and r["phase"] == ph]
            if not row:
                continue
            label = "start of on" if ph == 0.0 else "middle of on"
            cells = ["%.3f A%s" % (r["settled_a"], " *" if r["sample_blanked"] else "")
                     for r in row]
            lines.append("| %.2f A | %s | %s |" % (ref, label, " | ".join(cells)))
    edge = [r for r in rep["blanking"] if r["phase"] == 0.0]
    mid = [r for r in rep["blanking"] if r["phase"] == 0.5]
    top = rep["i_ref"]
    edge_top = [r for r in edge if r["i_ref"] == top]
    mid_top = [r for r in mid if r["i_ref"] == top]
    lines.append("")
    lines.append(textwrap.fill(
        "Sixth table: the blanking window, which is why a drive does not sample at the edge. Sampling "
        "at the start of the on interval settles %.3f A for a %.2f A reference with no blanking and "
        "%.3f A with %.0f us of it - the blanking pushes the sample up the ramp and recovers part of "
        "the bias, but it cannot reach the middle of a %.1f us on interval. The centre-aligned sample "
        "does not move at all across the same range (%.3f A), because the blanking never reaches it. "
        "So the blanking is not a cost on top of the sampling choice; it is the reason the choice is "
        "the middle."
        % (edge_top[0]["settled_a"], top, edge_top[-1]["settled_a"],
           1e6 * BLANKING_TIMES[-1], 1e6 * (1.0 / rep["fsw"] - rep["dead_time_s"]) * 0.5,
           mid_top[-1]["settled_a"]), width=92))
    lines.append("")
    lines.append("| loop bandwidth | %s |" % " | ".join(
        "tau %.0f us" % (1e6 * t) for t in SENSE_TAUS))
    lines.append("| --- | %s |" % " | ".join("---" for _ in SENSE_TAUS))
    for bw in FILTER_BANDWIDTHS:
        row = [r for r in rep["filter"] if r["bandwidth_hz"] == bw]
        lines.append("| %.0f Hz | %s |" % (bw, " | ".join(
            "%.2f A" % r["ripple_pp_a"] for r in row)))
    slow = [r for r in rep["filter"] if r["bandwidth_hz"] == FILTER_BANDWIDTHS[0]]
    fast = [r for r in rep["filter"] if r["bandwidth_hz"] == FILTER_BANDWIDTHS[-1]]
    lines.append("")
    lines.append(textwrap.fill(
        "Seventh table: a first-order filter on the current the loop sees, which the average-value "
        "design does not have. The cells are the peak-to-peak ripple at a %.2f A reference, and the "
        "settled mean stays within %.0f mA of the reference in every cell. At %.0f Hz the filter is "
        "invisible - %.2f A of ripple with none and %.2f A with %.0f us - because the loop is slow "
        "enough that the lag is nothing at its crossover. At %.0f Hz the same %.0f us lag turns "
        "%.2f A into %.2f A: a filter inside the loop is phase margin, and a design done on the "
        "average-value plant cannot see it. So the bandwidth a design table quotes is the bandwidth "
        "available without a filter, and the filter is what decides how much of it survives."
        % (rep["i_ref"], max(abs(r["error_ma"]) for r in rep["filter"]),
           FILTER_BANDWIDTHS[0], slow[0]["ripple_pp_a"], slow[-1]["ripple_pp_a"],
           1e6 * SENSE_TAUS[-1], FILTER_BANDWIDTHS[-1], 1e6 * SENSE_TAUS[-1],
           fast[0]["ripple_pp_a"], fast[-1]["ripple_pp_a"]), width=92))
    return "\n".join(lines)
