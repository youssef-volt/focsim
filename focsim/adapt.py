"""What a gain schedule buys when the bus sags, and what it cannot.

The design rule in this package is ``Kp = L*wc`` and ``Ki = R*wc``, and neither number mentions the
bus: the same gains are asked to work at 12 V and at 6 V. The bus decides something else - whether
the loop can *deliver* what those gains ask for. A step of ``i_ref`` needs ``L*wc*i_ref`` volts above
the steady value ``R*i + ke*wm``, so below that sum the loop is voltage-bound and the bandwidth in the
design is not the bandwidth the winding sees. `bus` measures that.

The usual answer is a gain schedule: redesign the gains at the bus you actually have. This measures
what that buys, and the answer is narrower than it sounds. Redesigning at the sagged bus does not
recover the volts - nothing does, short of raising the bus - so the schedule's honest product is a
loop that behaves *as designed* at a lower bandwidth. It converts an unpredictable loop into a
predictable slow one, which is worth having and is not the same thing as the original design working.

Every row runs the same step at the same bus with the same winding; the only difference is which
bandwidth the gains were designed for.
"""
import math
import textwrap

from . import loops, metrics, sim

#: bus voltages to sweep, V. The example motors run at 12 V, so this straddles it.
BUSES = (6.0, 9.0, 12.0, 15.0)


def bandwidth_fitting(motor, vmax, i_ref=5.0, wm=0.0):
    """The highest bandwidth whose voltage requirement fits ``vmax``, Hz, and the volts it needs."""
    v_steady = motor["R"] * i_ref + motor["ke"] * wm
    room = vmax - v_steady
    if room <= 0 or motor["L"] <= 0 or i_ref <= 0:
        return {"bandwidth_hz": 0.0, "v_steady": v_steady, "room_v": room}
    wc = room / (motor["L"] * i_ref)
    return {"bandwidth_hz": wc / (2.0 * math.pi), "v_steady": v_steady, "room_v": room}


def one(motor, bandwidth_hz, vmax, i_ref=5.0, wm=0.0, t_end=0.006, fsw=20000.0):
    """One bus voltage: the design made at the nominal bus, and the design made at this one."""
    fit = bandwidth_fitting(motor, vmax, i_ref=i_ref, wm=wm)
    # a schedule never asks for more than the design wanted: if the bus can fund more bandwidth than
    # the loop was designed for, the schedule is the design, not a faster loop
    sched_hz = min(bandwidth_hz, fit["bandwidth_hz"])
    out = {"vmax": vmax, "design_hz": bandwidth_hz, "fits_hz": sched_hz,
           "v_steady": fit["v_steady"], "room_v": fit["room_v"], "rows": {}}
    for tag, bw in (("fixed", bandwidth_hz), ("scheduled", sched_hz)):
        if bw <= 0.0:
            out["rows"][tag] = None
            continue
        g = loops.current_pi(motor, bw)
        res = sim.sim_current_step(motor, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                                   vmax=vmax, wm=wm, gains=(g["Kp"], g["Ki"]))
        mt = metrics.step_metrics(res["trace"], "i", i_ref)
        out["rows"][tag] = {"bandwidth_hz": bw, "kp": g["Kp"], "ki": g["Ki"],
                            "rise_s": mt.get("rise_s"), "overshoot_pct": mt.get("overshoot_pct"),
                            "settling_s": mt.get("settling_s"), "error_a": mt.get("error")}
    return out


def sweep(motor, bandwidth_hz=700.0, buses=BUSES, i_ref=5.0, wm=0.0, t_end=0.006, fsw=20000.0):
    return {"design_hz": bandwidth_hz, "i_ref": i_ref,
            "rows": [one(motor, bandwidth_hz, v, i_ref=i_ref, wm=wm, t_end=t_end, fsw=fsw)
                     for v in buses]}


def to_markdown(rep, motor_name=None, t_end=0.006):
    """Two tables rather than one: eight columns of numbers do not fit a page, and a clipped table
    is worse than two short ones."""
    lines = [textwrap.fill(
        "Current loop designed at %.0f Hz on %s, then run on each bus voltage. Fixed is the %.0f Hz "
        "design everywhere; scheduled is the same rule with the highest bandwidth that bus can fund, "
        "never more than the design asked for."
        % (rep["design_hz"], motor_name or "the motor", rep["design_hz"]), width=100), ""]
    for tag, title in (("fixed", "The design, unchanged, on each bus"),
                       ("scheduled", "The design made at that bus")):
        lines += ["%s:" % title, "",
                  "| bus | bandwidth | rise | overshoot | steady error |",
                  "| --- | --- | --- | --- | --- |"]
        for r in rep["rows"]:
            row = r["rows"].get(tag)
            if row is None:
                lines.append("| %.0f V | no bandwidth fits | - | - | - |" % r["vmax"])
                continue
            rise = ("%.0f us" % (1e6 * row["rise_s"]) if row["rise_s"] is not None
                    else "not within %.0f ms" % (1e3 * t_end))
            lines.append("| %.0f V | %.0f Hz | %s | %.1f%% | %+.3f A |"
                         % (r["vmax"], row["bandwidth_hz"], rise, row["overshoot_pct"],
                            row["error_a"]))
        lines.append("")
    return "\n".join(lines).rstrip()
