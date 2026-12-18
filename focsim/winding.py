"""How long a winding has, at a current, before it is as hot as the hot tables assume.

The hot-winding section runs a loop at 20, 80 and 120 C and reports what the resistance does to it.
It cannot say how a winding gets to 120 C, which is the question a duty cycle asks: at this current,
how long until the insulation is at its class limit, and is the loop still funded when it gets there.

This is a lumped first-order model. Copper loss ``i^2 R(T)`` is the only heat source, the winding has
one thermal resistance to ambient and one thermal capacity, and R rises with T at copper's own
coefficient. Both thermal parameters are assumed, not measured, and there is no airflow, no iron loss,
no end-winding hot spot and no cooling curve after the current stops - a real winding's hottest point
is inside the slot and hotter than this node by an amount this model cannot see.
"""
import math

from . import adapt

#: ambient the example duties are run in, C
AMBIENT_C = 25.0

#: insulation class limits, C. B is 130 C and F is 155 C; the limit is a class, not a measurement.
CLASS_LIMITS = {"B": 130.0, "F": 155.0, "H": 180.0}


def r_at(motor, temp_c, ref_c=20.0, alpha=adapt.ALPHA_COPPER):
    """Copper resistance at a winding temperature, ohms."""
    return motor["R"] * (1.0 + alpha * (temp_c - ref_c))


def copper_loss_w(motor, i_a, temp_c):
    return i_a * i_a * r_at(motor, temp_c)


def steady_state_c(motor, i_a, ambient_c=AMBIENT_C, ref_c=20.0):
    """The temperature the winding settles at, solved with its own resistance rising.

    ``T = ambient + Rth * i^2 * R(T)`` has a closed form, because R is linear in T, but the fixed
    point is easier to read and the iteration is three passes from ambient.
    """
    rth = motor["rth_k_per_w"]
    temp = ambient_c
    for _ in range(60):
        nxt = ambient_c + rth * copper_loss_w(motor, i_a, temp)
        if abs(nxt - temp) < 1e-9:
            break
        temp = nxt
    return temp


def time_to_c(motor, i_a, limit_c, ambient_c=AMBIENT_C, dt=0.5, t_end=1.0e6):
    """Seconds until the winding reaches ``limit_c``, or None if it settles below it.

    Euler on ``C dT/dt = i^2 R(T) - (T - ambient) / Rth``, with R re-evaluated each step: the same
    integration the rest of this package uses, at the time scale heat moves on.
    """
    if steady_state_c(motor, i_a, ambient_c) <= limit_c:
        return None
    rth, cth = motor["rth_k_per_w"], motor["cth_j_per_k"]
    temp, t = ambient_c, 0.0
    while t < t_end:
        dtemp = (copper_loss_w(motor, i_a, temp) - (temp - ambient_c) / rth) / cth
        temp += dt * dtemp
        t += dt
        if temp >= limit_c:
            return t
    return None


def duty(motor, currents, limit_c, ambient_c=AMBIENT_C, bandwidth_hz=700.0, wm=0.0):
    """One row per current: where it settles, how long to the limit, and what the loop has left."""
    rows = []
    for i_a in currents:
        settle = steady_state_c(motor, i_a, ambient_c)
        t_hit = time_to_c(motor, i_a, limit_c, ambient_c)
        hot = adapt.hot_motor(motor, limit_c)
        need = hot["R"] * i_a + hot["ke"] * wm
        fits = adapt.bandwidth_fitting(hot, hot["vmax"], i_a, wm=wm)
        rows.append({
            "current_a": i_a,
            "steady_c": settle,
            "time_to_limit_s": t_hit,
            "r_ratio_at_limit": r_at(motor, limit_c) / motor["R"],
            "v_steady_at_limit": need,
            "vmax": hot["vmax"],
            "voltage_bound_at_limit": need > hot["vmax"],
            "funded_hz_at_limit": fits["bandwidth_hz"],
            "design_hz": bandwidth_hz,
            "design_funded": fits["bandwidth_hz"] >= bandwidth_hz,
        })
    return {"limit_c": limit_c, "ambient_c": ambient_c, "bandwidth_hz": bandwidth_hz,
            "wm": wm, "rows": rows}


#: the winding temperature a hold is measured against
LIMIT_C = 120.0


def current_for_c(motor, limit_c=LIMIT_C, ambient_c=AMBIENT_C, hi=200.0):
    """The current the winding can hold for ever at ``limit_c``, by bisection on the steady state."""
    if steady_state_c(motor, hi, ambient_c) < limit_c:
        return None
    lo, hi_i = 0.0, hi
    for _ in range(60):
        mid = 0.5 * (lo + hi_i)
        if steady_state_c(motor, mid, ambient_c) < limit_c:
            lo = mid
        else:
            hi_i = mid
    return 0.5 * (lo + hi_i)


def field_weakening_hold(motor, iq_a=5.0, speeds_hz=(0.0, 50.0, 100.0, 150.0, 200.0, 300.0),
                         limit_c=LIMIT_C, ambient_c=AMBIENT_C):
    """How long a field-weakening operating point can be held, and what stops it first.

    Field weakening trades d-axis current for speed, and the Limits said there is no thermal limit on
    holding that current. This composes the two modules that do exist: the d-axis current the voltage
    rail demands at each speed, and the winding's own rise to ``limit_c`` at the resulting total
    current. The answer is which limit binds first - the rail, which stops the point existing at all,
    or the winding, which stops it being held.
    """
    import math
    from . import fieldweakening as fw
    rows = []
    for hz in speeds_hz:
        point = fw.point(motor, iq_a, hz)
        row = {"we_hz": hz, "id_a": point["id_a"], "iq_a": point["iq_a"],
               "voltage_pct": point["voltage_pct"], "fits": point["fits"],
               "total_a": math.hypot(point["id_a"], point["iq_a"]),
               "hold_s": None, "bound_by": "the rail"}
        if point["fits"]:
            hold = time_to_c(motor, row["total_a"], limit_c, ambient_c)
            row["hold_s"] = hold
            row["bound_by"] = "the winding" if hold is not None else "nothing"
        rows.append(row)
    return {"motor": motor.get("name"), "iq_a": iq_a, "limit_c": limit_c, "rows": rows}


def field_weakening_markdown(rep):
    lines = ["| electrical speed | id | total current | voltage used | can it be held |"
             " bound by |",
             "| ---: | ---: | ---: | ---: | ---: | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz | %+.2f A | %.2f A | %.0f%% | %s | %s |" % (
            r["we_hz"], r["id_a"], r["total_a"], r["voltage_pct"],
            ("%.0f s" % r["hold_s"]) if r["hold_s"] is not None else
            ("yes" if r["fits"] else "no"),
            r["bound_by"]))
    return "\n".join(lines)


def to_markdown(rep, motor_name=None):
    lines = []
    for r in rep["rows"]:
        if r["time_to_limit_s"] is None:
            when = "never, settles at %.0f C" % r["steady_c"]
        else:
            when = "%.0f s" % r["time_to_limit_s"]
        lines.append("| %.0f | %s | %.2f | %.2f of %.2f | %.0f | %s |" % (
            r["current_a"], when, r["r_ratio_at_limit"], r["v_steady_at_limit"], r["vmax"],
            r["funded_hz_at_limit"],
            "yes" if r["design_funded"] else "no"))
    head = ("| current (A) | time to %.0f C | R ratio at %.0f C | R*i at %.0f C, of vmax | "
            "bandwidth that fits there (Hz) | %.0f Hz design funded |"
            % (rep["limit_c"], rep["limit_c"], rep["limit_c"], rep["bandwidth_hz"]))
    sep = "| ---: | --- | ---: | --- | ---: | --- |"
    return "\n".join([head, sep, *lines])
