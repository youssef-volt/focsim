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


#: copper's temperature coefficient, 1/K. Assumed, and it is the only thing here that changes with
#: heat: a real winding's magnets weaken a little too, but the resistance is the term that moves the
#: loop, and it moves it by 40% between a cold bench and a hot one.
ALPHA_COPPER = 0.0039

#: how much the magnets weaken with heat, per K. Assumed: NdFeB loses about 0.12% of its remanence
#: per kelvin, and that shows up as a falling back-EMF constant. It pushes the other way from the
#: resistance - less back-EMF is less volts to overcome - and it costs torque per amp, which a current
#: loop cannot see at all.
KE_ALPHA_PER_K = -0.0012

#: winding temperatures to report, degrees C. The first is the bench the parameters were written on.
TEMPS = (20.0, 80.0, 120.0)


def hot_motor(motor, temp_c, ref_c=20.0, alpha=ALPHA_COPPER, ke_alpha=KE_ALPHA_PER_K):
    """The same winding at a higher temperature: R rises, and the magnets weaken."""
    out = dict(motor)
    out["R"] = motor["R"] * (1.0 + alpha * (temp_c - ref_c))
    out["ke"] = motor["ke"] * (1.0 + ke_alpha * (temp_c - ref_c))
    return out


def hot_sweep(motor, temps=TEMPS, bandwidth_hz=700.0, i_ref=5.0, wm=0.0, t_end=0.006,
              fsw=20000.0, ke_alpha=KE_ALPHA_PER_K):
    """The loop designed cold, and the loop designed at each temperature, on the hot winding.

    The design rule's integral gain is ``Ki = R*wc``, so a winding that is 40% hotter gets an
    integral that is 40% slow if the gains were computed cold, and the proportional gain is right
    either way because it does not contain R. That is the whole prediction; the table is what the
    simulation does with it.
    """
    cold = loops.current_pi(motor, bandwidth_hz)
    rows = []
    for temp in temps:
        plant = hot_motor(motor, temp, ke_alpha=ke_alpha)
        hot = loops.current_pi(plant, bandwidth_hz)
        need = sim.headroom_requirement(plant, bandwidth_hz, i_ref, wm=wm)
        funds = bandwidth_fitting(plant, plant["vmax"], i_ref, wm=wm)
        row = {"temp_c": temp, "R_ohm": plant["R"], "ki_ratio": hot["Ki"] / cold["Ki"],
               "funded_hz": funds["bandwidth_hz"],
               "ke_ratio": plant["ke"] / motor["ke"], "torque_per_amp": plant["ke"] / motor["ke"],
               "v_required": need["v_required"], "vmax": need["vmax"],
               "voltage_bound": need["v_required"] > need["vmax"], "rows": {}}
        for tag, g in (("cold", cold), ("hot", hot)):
            res = sim.sim_current_step(plant, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                                       vmax=plant["vmax"], wm=wm, gains=(g["Kp"], g["Ki"]))
            mt = metrics.step_metrics(res["trace"], "i", i_ref)
            row["rows"][tag] = {"rise_s": mt.get("rise_s"), "overshoot_pct": mt.get("overshoot_pct"),
                                "settling_s": mt.get("settling_s"), "error_a": mt.get("error")}
        rows.append(row)
    return {"design_hz": bandwidth_hz, "i_ref": i_ref, "alpha": ALPHA_COPPER, "rows": rows}


def adapt_from_estimate(motor, t_true_c=100.0, biases_k=(0.0, -5.1, 5.1), bandwidth_hz=700.0,
                        i_ref=5.0, wm=0.0, t_end=0.006, fsw=20000.0):
    """The gains the drive designs from its own estimate, run on the winding it actually has.

    The Limits say nothing feeds the estimate back into a gain, and the limit half is priced. This is
    the gain half, and it inherits the estimate's error: the drive believes a temperature, designs
    ``Ki = R(T_believed) wc`` from it, and the plant it is plugged into has ``R(T_true)``. So the loop
    gain is off by the ratio of the two resistances, which is ``alpha`` times the bias - and the
    question the table answers is whether that is worth the trouble, against the cold gains the rest
    of this package uses.

    ``biases_k`` is what the estimate is wrong by; 5.1 K per milliohm of unmodelled series resistance
    is the figure the estimate section measures.
    """
    plant = hot_motor(motor, t_true_c)
    cold = loops.current_pi(motor, bandwidth_hz)
    truth = loops.current_pi(plant, bandwidth_hz)
    rows = []
    for bias in biases_k:
        believed = hot_motor(motor, t_true_c + bias)
        gains = loops.current_pi(believed, bandwidth_hz)
        res = sim.sim_current_step(plant, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                                   vmax=plant["vmax"], wm=wm, gains=(gains["Kp"], gains["Ki"]))
        mt = metrics.step_metrics(res["trace"], "i", i_ref)
        rows.append({"bias_k": bias, "t_believed_c": t_true_c + bias,
                     "ki_ratio_to_truth": gains["Ki"] / truth["Ki"],
                     "r_ratio": believed["R"] / plant["R"],
                     "rise_s": mt.get("rise_s"), "overshoot_pct": mt.get("overshoot_pct"),
                     "settling_s": mt.get("settling_s"), "error_a": mt.get("error")})
    cold_res = sim.sim_current_step(plant, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                                    vmax=plant["vmax"], wm=wm,
                                    gains=(cold["Kp"], cold["Ki"]))
    cold_mt = metrics.step_metrics(cold_res["trace"], "i", i_ref)
    return {"t_true_c": t_true_c, "rows": rows,
            "cold": {"rise_s": cold_mt.get("rise_s"), "settling_s": cold_mt.get("settling_s"),
                     "overshoot_pct": cold_mt.get("overshoot_pct")}}


def adapt_from_estimate_markdown(rep) -> str:
    out = ["| what the estimate is wrong by | believed winding | Ki against the true design | rise | overshoot | settling |",
           "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        out.append("| %+.1f K | %.1f C | %.3f | %s | %s | %s |" % (
            r["bias_k"], r["t_believed_c"], r["ki_ratio_to_truth"],
            "-" if r["rise_s"] is None else "%.3f ms" % (1000.0 * r["rise_s"]),
            "-" if r["overshoot_pct"] is None else "%.1f%%" % r["overshoot_pct"],
            "-" if r["settling_s"] is None else "%.3f ms" % (1000.0 * r["settling_s"])))
    return "\n".join(out)


def hot_markdown(rep, motor_name=None, t_end=0.006):
    lines = [textwrap.fill(
        "Current loop designed at %.0f Hz on the winding at 20 C, then run on the same winding at %s "
        "C. Cold gains are the design's, unchanged; hot gains are the same rule at that temperature's "
        "resistance. Copper is assumed at %.4f per K and the magnets at %.4f per K, both handbook "
        "numbers rather than measurements."
        % (rep["design_hz"], ", ".join("%.0f" % r["temp_c"] for r in rep["rows"]), rep["alpha"],
           KE_ALPHA_PER_K), width=100), "",
        "| winding | R | Ke | volts needed | bus funds | rise, cold gains | rise, hot gains |",
        "| --- | --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        cells = []
        for tag in ("cold", "hot"):
            row = r["rows"][tag]
            cells.append("%.0f us" % (1e6 * row["rise_s"]) if row["rise_s"] is not None
                         else "not within %.0f ms" % (1e3 * t_end))
        funds = ("%.0f Hz" % r["funded_hz"]) if r["funded_hz"] > 0.5 else "nothing"
        lines.append("| %.0f C | %.1f mOhm | %.2fx | %.1f V | %s | %s | %s |"
                     % (r["temp_c"], 1e3 * r["R_ohm"], r["ke_ratio"], r["v_required"],
                        funds, cells[0], cells[1]))
    return "\n".join(lines)
