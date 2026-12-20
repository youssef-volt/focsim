"""What the missing cross coupling would do, measured instead of asserted.

The rest of this package designs and simulates one axis, the q axis, and the README says so
under Limits. That is a real limitation, so it deserves a number rather than an adjective.

Here the plant has both axes:

    L did/dt = vd - R id + we L iq
    L diq/dt = vq - R iq - we L id - (ke / p) we

and the controller is the same q-axis PI the rest of the tool designs, with no d-axis
controller and no decoupling term. That is what happens when someone takes the single-axis
design and runs it on a real motor: the d axis is left to drift. At steady state the drift is
id = we L iq / R, which grows with speed, so at a high enough electrical frequency the d axis
carries more current than the q axis was ever asked for, and the voltage that should have
gone into torque is going into a current that produces none.

`decoupled=True` adds the usual feedforward vd = -we L iq and a d-axis PI holding id at zero,
so the same experiment can show what the term is worth. Everything is still a model: no
saturation, no iron loss, no temperature.

Both PIs use conditional integration: when a command is clamped at the bus, its integrator stops
where it is instead of charging against a voltage the inverter cannot deliver. That matters above
the bus ceiling, where the d command sits at the rail for the whole run.
"""
import math
import textwrap

import numpy as np

from . import loops, metrics, motor as motor_mod


def steady_state_d_current(motor, iq, we_rad_s):
    """The d-axis current a decoupling-free controller settles at, from the plant equations."""
    return we_rad_s * motor["L"] * iq / motor["R"]


def simulate(motor, bandwidth_hz, iq_ref=5.0, we_hz=0.0, t_end=0.004, fsw=20000.0,
             substeps=40, decoupled=False, vmax=None, bemf_feedforward=True, id_ref_a=0.0,
             vector_limit=False):
    """Both axes, one q-axis PI designed by the single-axis method, optional decoupling.

    ``vector_limit`` clamps the voltage *vector* to vmax instead of clamping each axis separately.
    Both are models of an inverter; only the vector one matches the constraint the steady-state
    sections solve (vd^2 + vq^2 <= vmax^2). The per-axis clamp is the older behaviour and stays the
    default so every published number is unchanged; `clamp_effect` prices the difference.

    ``decoupled`` cancels both cross-coupling terms, ``-we*L*iq`` on the d axis and ``+we*L*id`` on
    the q axis. The q one is zero until a d-axis reference is non-zero, which is why it was missing
    for so long: every other section here held id at zero, where the asymmetry cannot be seen. It is
    6.1 V at 1818 Hz on the 5065 with 4.45 A of field-weakening current.

    ``id_ref_a`` is what the d-axis PI is asked to hold. Zero is the usual command and every number
    published before this existed. A negative value is field weakening: the d axis is asked to cancel
    part of the magnet flux, and whether the loop can actually hold that current at that speed is a
    different question from whether the steady-state equations allow it - at the top of the range the
    bus is spent, and a PI with no volts left cannot track anything.
    """
    Ts = 1.0 / fsw
    dt = Ts / substeps
    we = 2 * math.pi * we_hz
    wm = we / motor.get("pole_pairs", 7)      # ke is per mechanical rad/s, so the back-EMF is ke*wm
    pi = loops.current_pi(motor, bandwidth_hz)
    Kp, Ki = pi["Kp"], pi["Ki"]
    vmax = motor["vmax"] if vmax is None else vmax
    L, R = motor["L"], motor["R"]
    iq_pi = loops.current_pi(motor, bandwidth_hz)   # same gains on d when decoupling is on

    id_c, iq_c = 0.0, 0.0
    integ_d, integ_q = 0.0, 0.0
    trace = []
    t = 0.0
    n = int(round(t_end / dt))
    for k in range(n):
        if k % substeps == 0:
            # controller update, zero-order hold
            vd = 0.0
            trial_d = integ_d
            if decoupled:
                err_d = id_ref_a - id_c
                trial_d = integ_d + iq_pi["Ki"] * Ts * err_d
                vd = iq_pi["Kp"] * err_d + trial_d - we * L * iq_c
            err_q = iq_ref - iq_c
            trial_q = integ_q + Ki * Ts * err_q
            vq = Kp * err_q + trial_q + (motor["ke"] * wm if bemf_feedforward else 0.0)
            if decoupled:
                # the q axis carries the d axis's flux as well as the magnet's: diq has a -we*L*id
                # term, and the d axis below cancels its own cross term while this one was never
                # cancelled. At field weakening id is amps of d current, so we*L*id is volts - 6.1 V
                # at 1818 Hz on the 5065 - and leaving it to the integrator is what made a decoupled
                # loop fail above base speed with the bus still only 80% used.
                vq += we * L * id_c
            if vector_limit:
                mag = math.hypot(vd, vq)
                if mag > vmax:
                    # the bridge holds the vector inside the circle, so both components give way
                    vd_cmd, vq_cmd = vd * vmax / mag, vq * vmax / mag
                    if decoupled:
                        # the d axis is the field-weakening actuator and the q axis is what saturates,
                        # so freezing both integrators at the limit freezes the only way out of it:
                        # the loop then settles with id short of the value that would unload the q
                        # axis. The d integrator keeps integrating; the q one does not.
                        integ_d = trial_d
                else:
                    vd_cmd, vq_cmd = vd, vq
                    integ_q = trial_q
                    if decoupled:
                        integ_d = trial_d
            else:
                vd_cmd = max(-vmax, min(vmax, vd)) if decoupled else 0.0
                if decoupled and vd == vd_cmd:
                    integ_d = trial_d   # conditional integration, the same rule as the q loop
                vq_cmd = max(-vmax, min(vmax, vq))
                if (vq == vq_cmd):
                    integ_q = trial_q
        # plant
        did = (vd_cmd - R * id_c + we * L * iq_c) / L
        diq = (vq_cmd - R * iq_c - we * L * id_c - motor["ke"] * wm) / L
        id_c += did * dt
        iq_c += diq * dt
        t += dt
        if k % (substeps * 2) == 0:
            trace.append({"t": t, "id": id_c, "iq": iq_c, "vd": vd_cmd, "vq": vq_cmd,
                          "integ_d": integ_d})
    # the final state, not the last trace sample: the trace is written every second control period,
    # so a run shorter than that would otherwise report a state up to 100 us before its own end
    last = {"id": id_c, "iq": iq_c}
    peak_v = max(max(abs(p["vd"]), abs(p["vq"])) for p in trace) if trace else 0.0
    return {"trace": trace, "id_final": last["id"], "iq_final": last["iq"], "id_ref_a": id_ref_a,
            "vector_limit": bool(vector_limit),
            "iq_error": iq_ref - last["iq"], "we_hz": we_hz, "decoupled": decoupled,
            "peak_voltage_v": peak_v, "voltage_limited": peak_v >= vmax - 1e-9,
            "integ_d": integ_d}


def max_electrical_hz(motor, iq_ref=5.0, vmax=None):
    """Electrical frequency at which the bus can just hold iq against back-EMF and coupling.

    ke*wm + R*iq + we*L*iq <= vmax, solved for we, where wm = we / p is the mechanical speed and
    ke is V per mechanical rad/s. Above this the drive saturates and the numbers stop meaning
    anything, so the sweep below stays underneath it.
    """
    vmax = motor["vmax"] if vmax is None else vmax
    p = motor.get("pole_pairs", 7)
    return (vmax - motor["R"] * iq_ref) / (motor["ke"] / p + motor["L"] * iq_ref) / (2 * math.pi)


#: how far off a reference still counts as holding it, A
HOLD_TOL_A = 0.5


#: how copper's resistance rises with temperature, per kelvin from 20 C. A handbook number, and the
#: same one the adapt section uses: 0.393%/K.
ALPHA_COPPER_PER_K = 0.00393


def resistance_at(r20_ohm: float, temp_c: float, alpha_per_k: float = ALPHA_COPPER_PER_K) -> float:
    """Winding resistance at a temperature, Ohm."""
    return r20_ohm * (1.0 + alpha_per_k * (temp_c - 20.0))


def hot_winding_case(temps_c=(20.0, 60.0, 100.0, 140.0), motors=("5065-hub", "2207-drone"),
                     iq_ref=5.0, alpha_per_k=ALPHA_COPPER_PER_K):
    """What a hot winding costs in speed range, at the bus voltage the drive actually has.

    The Limits say the dq model has no temperature in it, and the adapt section prices what a hot
    winding does to the *loop*: the integral is 39% slow on a winding at 120 C if the gains were
    designed cold. That is one consequence. The other is not about tuning at all: the same bus has to
    push more volts through more resistance to hold the same current, so the speed at which the drive
    runs out of voltage comes down. `max_electrical_hz` is exactly that speed, so this is the same
    solve with R moved.

    The temperature is an input, as it is everywhere in this package: what the winding reaches in a
    run is `winding`'s job, and nothing here couples the two.
    """
    rows = []
    for name in motors:
        m = motor_mod.get(name)
        base = None
        for t in temps_c:
            hot = dict(m)
            hot["R"] = resistance_at(m["R"], t, alpha_per_k)
            f = max_electrical_hz(hot, iq_ref)
            if base is None:
                base = f
            rows.append({"motor": name, "temp_c": t, "r_ohm": hot["R"],
                         "max_electrical_hz": f,
                         "lost_pct": 100.0 * (1.0 - f / base),
                         "max_mechanical_rpm": f * 60.0 / m.get("pole_pairs", 7)})
    return rows


def hot_winding_markdown(rows):
    lines = ["| motor | winding temperature | resistance | top electrical frequency at %.0f A |"
             " against cold |" % 5.0, "| --- | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %s | %.0f C | %.1f mOhm | %.0f Hz | %.1f%% |" % (
            r["motor"], r["temp_c"], 1000.0 * r["r_ohm"], r["max_electrical_hz"], r["lost_pct"]))
    lines.append("")
    worst = max(rows, key=lambda r: r["lost_pct"])
    same = [r for r in rows if r["motor"] == worst["motor"]]
    cold = same[0]
    lines.append(textwrap.fill(
        "A winding at %.0f C has %.0f%% more resistance than the same winding at 20 C, and the bus "
        "has to push the extra through it: on the %s the frequency at which the drive can still hold "
        "5 A falls %.1f%%, from %.0f Hz cold to %.0f Hz, and the other motor in the table loses "
        "%.1f%% over the same range. That is a speed range, not a tuning number - the current loop is "
        "fine at every one of these temperatures, it simply runs out of volts sooner. So 'no "
        "temperature in the dq model' costs a drive two different things, and the loop section above "
        "prices only one of them: the integral that goes slow, and this, the speed range that goes "
        "missing. The second is the smaller of the two at these currents and the one a car notices."
        % (worst["temp_c"], 100.0 * (worst["r_ohm"] / cold["r_ohm"] - 1.0), worst["motor"],
           worst["lost_pct"], cold["max_electrical_hz"], worst["max_electrical_hz"],
           max(r["lost_pct"] for r in rows if r["motor"] != worst["motor"])), width=92))
    return "\n".join(lines)


def hold_reference(motor, id_refs=(0.0, -4.45, -8.66), bandwidth_hz=1000.0, iq_ref=5.0,
                   fractions=(0.5, 0.75, 1.0, 1.15, 1.3), t_end=0.02, tol_a=HOLD_TOL_A):
    """Ask the d-axis PI for a current other than zero, and see whether it can hold it.

    Every other run in this file asks the d axis for zero. A real drive above base speed asks it for
    a negative current on purpose, because that is what field weakening is, and whether the loop can
    deliver that current at that speed is a different question from whether the steady-state
    equations allow it. This runs the decoupled controller at each of ``id_refs`` over a sweep of
    electrical frequencies and reports what the d axis actually settled at, whether the q axis held
    its own reference, and the peak voltage the run asked for.

    The reference is a constant for the run, not a law that moves with the error: a field-weakening
    loop that decides its own d reference is not modelled here.
    """
    ceiling = max_electrical_hz(motor, iq_ref)
    rows = []
    for f in fractions:
        we = ceiling * f
        refs = []
        for d in id_refs:
            r = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=we, t_end=t_end,
                         decoupled=True, id_ref_a=d)
            refs.append({"id_ref_a": d, "id_final_a": r["id_final"],
                         "id_error_a": d - r["id_final"],
                         "holds_id": abs(d - r["id_final"]) <= tol_a,
                         "iq_error_a": r["iq_error"],
                         "holds_iq": abs(r["iq_error"]) <= tol_a,
                         "peak_voltage_v": r["peak_voltage_v"]})
        rows.append({"fraction": f, "we_hz": we, "refs": refs})

    def reach(d):
        """Highest fraction of the id=0 ceiling at which the loop holds both references."""
        def holds(f):
            r = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=ceiling * f, t_end=t_end,
                         decoupled=True, id_ref_a=d)
            return abs(d - r["id_final"]) <= tol_a and abs(r["iq_error"]) <= tol_a
        if not holds(0.0):
            return 0.0
        lo, hi = 0.0, 5.0
        if holds(hi):
            return hi
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            if holds(mid):
                lo = mid
            else:
                hi = mid
        return lo

    reach_by_ref = [{"id_ref_a": d, "fraction": reach(d), "we_hz": ceiling * reach(d),
                     "total_a": math.hypot(d, iq_ref)} for d in id_refs]
    return {"motor": motor.get("name"), "bandwidth_hz": bandwidth_hz, "iq_ref_a": iq_ref,
            "reach": reach_by_ref,
            "vector_limit_hz": ceiling, "id_refs_a": list(id_refs), "rows": rows,
            "tol_a": tol_a, "vmax_v": motor["vmax"]}


def hold_reference_markdown(rep):
    vmax = rep["vmax_v"]
    head = ["d ref %+.2f A: settled | q error | peak V" % d for d in rep["id_refs_a"]]
    lines = ["| electrical frequency | " + " | ".join(head) + " |",
             "| --- | " + " | ".join("--- | --- | ---" for _ in rep["id_refs_a"]) + " |"]
    for r in rep["rows"]:
        cells = []
        for c in r["refs"]:
            cells.append("%+.2f A%s | %+.2f A%s | %.1f%s" % (
                c["id_final_a"], "" if c["holds_id"] else ", lost",
                c["iq_error_a"], "" if c["holds_iq"] else ", lost",
                c["peak_voltage_v"], " (rail)" if c["peak_voltage_v"] >= vmax - 1e-9 else ""))
        lines.append("| %.0f Hz (%.2fx) | " % (r["we_hz"], r["fraction"]) + " | ".join(cells) + " |")
    lines.append("")
    lines.append("| d reference | total current | holds to | of the id=0 ceiling |")
    lines.append("| --- | --- | --- | --- |")
    base = rep["reach"][0]["fraction"]
    for r in rep["reach"]:
        lines.append("| %+.2f A | %.1f A | %.0f Hz | %.2fx%s |" % (
            r["id_ref_a"], r["total_a"], r["we_hz"], r["fraction"],
            "" if base <= 0 else (" (+%.0f%%)" % (100.0 * (r["fraction"] / base - 1.0)))))
    return "\n".join(lines)


def clamp_effect(motor, bandwidth_hz=1000.0, iq_ref=5.0, t_end=0.02, tol_a=HOLD_TOL_A):
    """What the two voltage-clamp conventions are worth: per-axis, and the vector.

    Both runs have the d axis held at zero, because that is the case where the clamp is the only
    thing that differs. The steady-state sections solve |v| <= vmax. The simulator has always clamped each component at
    vmax on its own, which allows a magnitude up to sqrt(2) vmax, so it can hold a reference at a
    speed the equations call impossible. This runs both conventions and reports the highest speed at
    which each still holds the q reference, which is the size of the difference.
    """
    ceiling = max_electrical_hz(motor, iq_ref)

    def holds(fraction, vector):
        r = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=ceiling * fraction, t_end=t_end,
                     decoupled=True, vector_limit=vector)
        return abs(r["iq_error"]) <= tol_a

    def highest(vector):
        lo, hi = 0.0, 2.5
        if not holds(lo, vector):
            return 0.0
        if holds(hi, vector):
            return ceiling * hi
        for _ in range(20):
            mid = 0.5 * (lo + hi)
            if holds(mid, vector):
                lo = mid
            else:
                hi = mid
        return ceiling * lo

    rows = []
    for f in (0.8, 1.0, 1.1, 1.2, 1.3):
        a = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=ceiling * f, t_end=t_end,
                     decoupled=True)
        b = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=ceiling * f, t_end=t_end,
                     decoupled=True, vector_limit=True)
        rows.append({"fraction": f, "we_hz": ceiling * f,
                     "iq_error_per_axis_a": a["iq_error"],
                     "iq_error_vector_a": b["iq_error"],
                     "holds_per_axis": abs(a["iq_error"]) <= tol_a,
                     "holds_vector": abs(b["iq_error"]) <= tol_a})
    return {"motor": motor.get("name"), "bandwidth_hz": bandwidth_hz, "iq_ref_a": iq_ref,
            "vector_limit_hz": ceiling,
            "per_axis_ceiling_hz": highest(False), "vector_ceiling_hz": highest(True),
            "rows": rows}


def clamp_effect_markdown(rep):
    lines = ["| electrical frequency | q error, per-axis clamp | q error, vector clamp |",
             "| --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz (%.1fx) | %+.2f A%s | %+.2f A%s |" % (
            r["we_hz"], r["fraction"], r["iq_error_per_axis_a"],
            "" if r["holds_per_axis"] else ", lost", r["iq_error_vector_a"],
            "" if r["holds_vector"] else ", lost"))
    lines.append("")
    lines.append(textwrap.fill(
        "The vector limit is met at %.0f Hz. Clamping each axis on its own holds the reference to "
        "%.0f Hz (%.0f%% of it) and clamping the vector holds it to %.0f Hz, so the per-axis "
        "convention is worth %.0f%% more speed than the equations allow - the bridge is being asked "
        "for up to sqrt(2) times the bus it has."
        % (rep["vector_limit_hz"], rep["per_axis_ceiling_hz"],
           100.0 * rep["per_axis_ceiling_hz"] / rep["vector_limit_hz"] if rep["vector_limit_hz"] else 0.0,
           rep["vector_ceiling_hz"],
           100.0 * (rep["per_axis_ceiling_hz"] / rep["vector_ceiling_hz"] - 1.0)
           if rep["vector_ceiling_hz"] else 0.0), width=92))
    return "\n".join(lines)


def sweep(motor, bandwidth_hz=1000.0, iq_ref=5.0, speeds_hz=None):
    """The d-axis current and the q-axis shortfall against electrical frequency, both ways."""
    if speeds_hz is None:
        ceiling = max_electrical_hz(motor, iq_ref)
        speeds_hz = [round(ceiling * f, 1) for f in (0.0, 0.25, 0.5, 0.75, 1.0)]
    out = []
    for f in speeds_hz:
        # 25 ms: ten time constants of the slowest winding here (120 uH into 50 mOhm, 2.4 ms)
        free = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=f, decoupled=False, t_end=0.025)
        fixed = simulate(motor, bandwidth_hz, iq_ref=iq_ref, we_hz=f, decoupled=True, t_end=0.025)
        out.append({
            "we_hz": f,
            "id_no_decoupling_a": free["id_final"],
            "id_analytic_a": steady_state_d_current(motor, iq_ref, 2 * math.pi * f),
            "iq_error_no_decoupling_a": free["iq_error"],
            "id_decoupled_a": fixed["id_final"],
            "iq_error_decoupled_a": fixed["iq_error"],
            "voltage_limited": free["voltage_limited"],
        })
    return out


def _no_negative_zero(x):
    """Round a value that is zero within the printed precision to a positive zero."""
    return 0.0 if abs(x) < 5e-3 else x


def report(motor, bandwidth_hz=1000.0, iq_ref=5.0):
    """A short text block for the README and the CLI."""
    rows = sweep(motor, bandwidth_hz=bandwidth_hz, iq_ref=iq_ref)
    ceiling = max_electrical_hz(motor, iq_ref)
    lines = ["%s, %.0f Hz loop, %.1f A reference, back-EMF fed forward in both cases."
             % (motor["label"], bandwidth_hz, iq_ref),
             "The bus runs out at %.0f Hz electrical, so the sweep stops there: above it the "
             "inverter saturates and the numbers stop meaning anything." % ceiling,
             "",
             "| electrical frequency | d-axis current, no decoupling | analytic we*L*iq/R | "
             "q-axis shortfall | d-axis current, decoupled | bus |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        # a held axis settles within rounding of zero, and "%.2f" prints that as -0.00 on some
        # machines and 0.00 on others, so the README block would not reproduce from a clone
        lines.append("| %.0f Hz | %.2f A | %.2f A | %.2f A | %.2f A | %s |" % (
            r["we_hz"], _no_negative_zero(r["id_no_decoupling_a"]),
            _no_negative_zero(r["id_analytic_a"]),
            _no_negative_zero(r["iq_error_no_decoupling_a"]),
            _no_negative_zero(r["id_decoupled_a"]),
            "limited" if r["voltage_limited"] else "ok"))
    return "\n".join(lines)


#: the three ways to run the speed cascade, as (label, kwargs for sim.speed_step)
SPEED_CASES = (
    ("single axis (this package's sim)", {}),
    ("two axes, no d controller", {"two_axis": True}),
    ("two axes, d PI and feedforward", {"two_axis": True, "d_control": "pi"}),
)


def speed_comparison(motor, current_bandwidth_hz=1000.0, speed_bandwidth_hz=40.0, w_ref=300.0,
                     i_max=4.0, load_torque_step=0.020, t_end=0.30, fsw=20000.0):
    """Run the same speed cascade three ways and report what the d axis costs.

    The rest of the package simulates the q axis alone, so it cannot see the d-axis current that a
    real machine draws when nothing holds it at zero. This runs the identical speed loop and gains
    against the two-axis plant with vd = 0, and against the same plant with a d-axis PI and the
    feedforward terms, and reports the three side by side. Copper loss is the winding's own R i^2 at
    the final state, which is the part of the cost that shows up as heat rather than as speed.
    """
    from . import sim
    out = []
    for label, kw in SPEED_CASES:
        r = sim.sim_speed_step(motor, current_bandwidth_hz, speed_bandwidth_hz, w_ref=w_ref,
                               i_max=i_max, load_torque_step=load_torque_step, t_end=t_end,
                               fsw=fsw, **kw)
        last = r["trace"][-1]
        iq = last["i"]
        i_d = last.get("id", 0.0)
        mag = math.hypot(iq, i_d)
        out.append({
            "label": label,
            "final_w": last["w"],
            "speed_error_pct": 100.0 * (w_ref - last["w"]) / w_ref,
            "iq_a": iq, "id_a": i_d, "current_magnitude_a": mag,
            "copper_loss_w": motor["R"] * (iq * iq + i_d * i_d),
            "loss_vs_single_axis": None,
            "current_vs_single_axis": None,
        })
    base = out[0]
    for row in out:
        row["loss_vs_single_axis"] = (row["copper_loss_w"] / base["copper_loss_w"]
                                      if base["copper_loss_w"] else None)
        row["current_vs_single_axis"] = (row["current_magnitude_a"] / base["current_magnitude_a"]
                                        if base["current_magnitude_a"] else None)
    return {"motor": motor.get("label", motor.get("name")), "w_ref": w_ref, "i_max": i_max,
            "load_torque_step": load_torque_step, "pole_pairs": motor["pole_pairs"],
            "electrical_hz": motor["electrical_hz_at"](w_ref), "cases": out}


def speed_markdown(rep):
    lines = ["%s, speed reference %.0f rad/s (%.0f Hz electrical), current limit %.1f A, "
             "load step %.3f N m:" % (rep["motor"], rep["w_ref"], rep["electrical_hz"],
                                      rep["i_max"], rep["load_torque_step"]), "",
             "| how the cascade is run | settles at | error | iq | id | |i| | copper loss |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for c in rep["cases"]:
        lines.append("| %s | %.1f rad/s | %.1f%% | %.2f A | %.2f A | %.2f A | %.2f W |" % (
            c["label"], c["final_w"], c["speed_error_pct"], c["iq_a"], c["id_a"],
            c["current_magnitude_a"], c["copper_loss_w"]))
    worst = max(rep["cases"], key=lambda c: c["speed_error_pct"])
    base = rep["cases"][0]
    lines.append("")
    lines.append("The single-axis model and the decoupled run agree, which is the check that the "
                 "two-axis plant is wired up correctly: with id held at zero the q axis is the only "
                 "axis doing anything. The middle row is what the rest of this package cannot see - "
                 "the same design, the same gains, %.0f%% slower at this operating point and drawing "
                 "%.0f%% more current, because %.2f A of a %.1f A budget is going into a component "
                 "that produces no torque." % (
                     100.0 * (1.0 - worst["final_w"] / base["final_w"]),
                     100.0 * (worst["current_vs_single_axis"] - 1.0),
                     worst["id_a"], rep["i_max"]))
    return "\n".join(lines)


def limit_sweep(motor, limits=(3.0, 3.6, 4.0, 5.0, 6.0, 8.0), **kw):
    """How much the single-axis model misses as the current limit starts to bind.

    The comparison above is one operating point. The question a reader has next is whether their own
    operating point is affected, and the answer turns on one number: how much of the limit the d axis
    is taking. Below the point where the vector limit binds, the drift costs loss and nothing else -
    the speed the loop reaches is the same. Above it the q axis has to give up current, and the
    single-axis model keeps promising a speed the machine cannot hold.
    """
    rows = []
    for lim in limits:
        rep = speed_comparison(motor, i_max=lim, **kw)
        one, drift, fixed = rep["cases"]
        rows.append({
            "i_max_a": lim,
            "single_axis_w": one["final_w"],
            "no_d_control_w": drift["final_w"],
            "decoupled_w": fixed["final_w"],
            "shortfall_pct": 100.0 * (one["final_w"] - drift["final_w"]) / one["final_w"],
            "id_a": drift["id_a"],
            "id_share_pct": 100.0 * drift["id_a"] / lim,
            "magnitude_a": drift["current_magnitude_a"],
            "copper_loss_w": drift["copper_loss_w"],
            "single_axis_loss_w": one["copper_loss_w"],
        })
    # the smallest limit at which the single-axis answer is within 1% of the two-axis one: below it
    # the drift costs speed, above it the drift costs loss and nothing else
    safe = [r["i_max_a"] for r in rows if r["shortfall_pct"] <= 1.0]
    return {"motor": motor.get("label", motor.get("name")), "rows": rows,
            "safe_from_a": min(safe) if safe else None,
            "worst": max(rows, key=lambda r: r["shortfall_pct"])}


def limit_sweep_markdown(rep):
    lines = ["| current limit | single axis | no d control | shortfall | id | |i| | copper loss |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.1f A | %.1f rad/s | %.1f rad/s | %.1f%% | %.2f A | %.2f A | %.2f W |" % (
            r["i_max_a"], r["single_axis_w"], r["no_d_control_w"], r["shortfall_pct"],
            r["id_a"], r["magnitude_a"], r["copper_loss_w"]))
    lines.append("")
    safe, worst = rep["safe_from_a"], rep["worst"]
    if safe is None:
        lines.append("No limit in this range is loose enough for the single-axis answer to hold: the "
                     "shortfall is at least %.0f%%, worst at %.1f A." % (
                         min(r["shortfall_pct"] for r in rep["rows"]), worst["i_max_a"]))
    else:
        at_safe = next(r for r in rep["rows"] if r["i_max_a"] == safe)
        lines.append("The shortfall is worst at the tightest limit - %.0f%% at %.1f A, where the d "
                     "axis takes %.2f A of a %.1f A budget - and it disappears at %.1f A, above "
                     "which the q axis still gets everything it asks for and the missing d axis is a "
                     "thermal problem rather than a control problem. Copper loss rises even where the "
                     "speed does not: at %.1f A the two-axis run burns %.2f W where the single-axis "
                     "model says %.2f W, for the same speed." % (
                         worst["shortfall_pct"], worst["i_max_a"], worst["id_a"],
                         worst["i_max_a"], safe, safe, at_safe["copper_loss_w"],
                         at_safe["single_axis_loss_w"]))
    return "\n".join(lines)
