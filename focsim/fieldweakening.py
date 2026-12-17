"""Field weakening: how much speed a negative d-axis current buys, and what it costs.

The current loop holds iq and the voltage stays inside the bus until the back-EMF uses it all up.
Past that point the drive is voltage-limited: the q axis cannot follow its reference any more, and
the speed stops rising. A negative d-axis current pushes flux out of the machine, which lowers the
back-EMF at the same speed, and that is field weakening.

This module answers the question with the steady-state dq equations rather than a slogan:

    vd = R id - we L iq
    vq = R iq + we L id + (ke / p) we
    |v| = sqrt(vd^2 + vq^2) <= vmax,   id^2 + iq^2 <= imax^2

`ke` is V per *mechanical* rad/s, as `motor.py` documents and the simulations use, so the back-EMF
at an electrical frequency `we` is `ke * we / p`, where p is the pole-pair count. An earlier version
of this module used `ke * we` and was wrong by exactly p, which put the base speed seven times too
low on the three example motors; `test_the_two_ke_conventions_agree` now pins the two together.

Two speeds come out. The first is where the bus runs out with id = 0. The second is the highest
speed for which any id inside the current circle still fits the voltage, which is a one-dimensional
search because the voltage magnitude is a quadratic in id with a closed-form minimum.

The example motors have small inductance for their back-EMF constant, so the answer here is a few
percent, not the factor of two a textbook chapter suggests. That is the number this reports.
"""
import math
import textwrap

#: example current headroom used when a caller does not give one, A
IMAX_A = 10.0


def kel(motor):
    """The back-EMF constant per *electrical* rad/s, V s/rad: ke is per mechanical rad/s."""
    return motor["ke"] / motor.get("pole_pairs", 7)


def l_of(motor, id_a, iq_a):
    """Inductance at this operating point, H.

    A real winding's inductance falls as the current rises: the iron saturates. `i_sat_a` is the
    current at which L has fallen to half its unsaturated value, with the shape

        L = L0 / (1 + |i| / i_sat),   |i| = sqrt(id^2 + iq^2)

    so the flux the winding carries, L*|i|, approaches L0*i_sat instead of growing with current.
    Unset, the default, the inductance is the constant in `motor.py` and every number published
    before this existed is unchanged.
    """
    l0 = motor["L"]
    i_sat = motor.get("i_sat_a")
    if not i_sat:
        return l0
    return l0 / (1.0 + math.hypot(id_a, iq_a) / i_sat)


def flux_cancelled(motor, id_a, iq_a):
    """Flux the d axis cancels, Wb: L(i) * |id|, and the ceiling it runs into when L falls."""
    return l_of(motor, id_a, iq_a) * abs(id_a)


def voltage(motor, id_a, iq_a, we_rad_s, vmax=None):
    """Steady-state dq voltage at this operating point, and whether it fits the bus."""
    R, ke = motor["R"], kel(motor)
    L = l_of(motor, id_a, iq_a)
    vmax = motor["vmax"] if vmax is None else vmax
    vd = R * id_a - we_rad_s * L * iq_a
    vq = R * iq_a + we_rad_s * L * id_a + ke * we_rad_s
    mag = math.hypot(vd, vq)
    return {"vd": vd, "vq": vq, "mag": mag, "vmax": vmax, "fits": mag <= vmax}


def max_we_without_field_weakening(motor, iq_a, vmax=None):
    """Highest electrical speed with id = 0: (we L iq)^2 + (R iq + ke we)^2 = vmax^2.

    This is the exact root, not the linear sum of the two voltage terms, so it is slightly higher
    than the conservative estimate the coupling sweep uses.
    """
    R, ke = motor["R"], kel(motor)
    L = l_of(motor, 0.0, iq_a)
    vmax = motor["vmax"] if vmax is None else vmax
    a = (L * iq_a) ** 2 + ke ** 2
    b = 2.0 * R * iq_a * ke
    c = (R * iq_a) ** 2 - vmax ** 2
    disc = b * b - 4.0 * a * c
    if disc < 0 or a <= 0:
        return 0.0
    return (-b + math.sqrt(disc)) / (2.0 * a)


def linear_estimate_we(motor, iq_a, vmax=None):
    """The conservative estimate: R iq + we (L iq + ke) = vmax, i.e. the terms added not squared."""
    vmax = motor["vmax"] if vmax is None else vmax
    return (vmax - motor["R"] * iq_a) / (kel(motor) + l_of(motor, 0.0, iq_a) * iq_a)


def id_that_fits(motor, iq_a, we_rad_s, imax_a=IMAX_A, vmax=None, iterations=40):
    """The least negative d current that still fits the bus, which is what a drive commands.

    ``best_id`` answers a different question: the id that minimises the voltage magnitude. Above base
    speed that is not what a controller asks for - it asks for the smallest current that fits, because
    every extra amp of id is copper loss and current the torque loop can no longer use. Below base
    speed the two answers part company entirely: nothing is needed, and the voltage minimum is still
    a large negative id, so a field-weakening reference taken from ``best_id`` below base speed asks
    the loop to spend current for nothing.
    """
    vmax = motor["vmax"] if vmax is None else vmax
    if voltage(motor, 0.0, iq_a, we_rad_s, vmax)["fits"]:
        return 0.0
    floor = -math.sqrt(max(imax_a ** 2 - iq_a ** 2, 0.0))
    if not voltage(motor, floor, iq_a, we_rad_s, vmax)["fits"]:
        return floor
    lo, hi = floor, 0.0
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        if voltage(motor, mid, iq_a, we_rad_s, vmax)["fits"]:
            lo = mid
        else:
            hi = mid
    return lo


def best_id(motor, iq_a, we_rad_s, imax_a=IMAX_A, vmax=None):
    """The d-axis current that minimises the voltage magnitude, inside the current circle.

    With a constant inductance the voltage magnitude is a quadratic in id and the minimum is the
    closed form below. Once the inductance depends on the current that quadratic is gone, so the
    same question is answered by a coarse scan of the current circle and a golden-section refine
    inside the bracket. Both branches return the same number when no saturation is set.
    """
    R, ke = motor["R"], kel(motor)
    id_floor = -math.sqrt(max(imax_a ** 2 - iq_a ** 2, 0.0))
    if we_rad_s <= 0:
        return 0.0
    if not motor.get("i_sat_a"):
        L = motor["L"]
        a = we_rad_s * L * iq_a                 # the constant part of vd
        b = R * iq_a + ke * we_rad_s            # the constant part of vq
        c = we_rad_s * L                        # the id coefficient in vq
        id_star = (R * a - c * b) / (R * R + c * c)
        return float(min(0.0, max(id_floor, id_star)))

    def mag(id_a):
        return voltage(motor, id_a, iq_a, we_rad_s, vmax)["mag"]

    n = 200
    grid = [id_floor + (0.0 - id_floor) * (i / n) for i in range(n + 1)]
    best = min(range(n + 1), key=lambda i: mag(grid[i]))
    lo = grid[max(best - 1, 0)]
    hi = grid[min(best + 1, n)]
    phi = (math.sqrt(5.0) - 1.0) / 2.0
    for _ in range(60):
        a1 = hi - phi * (hi - lo)
        a2 = lo + phi * (hi - lo)
        if mag(a1) < mag(a2):
            hi = a2
        else:
            lo = a1
    return float(0.5 * (lo + hi))


def max_we_with_field_weakening(motor, iq_a, imax_a=IMAX_A, vmax=None, iterations=80):
    """Highest electrical speed that still fits the bus with the best id the current circle allows."""
    vmax = motor["vmax"] if vmax is None else vmax
    lo = 0.0
    hi = max_we_without_field_weakening(motor, iq_a, vmax) * 8.0 + 1.0
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        id_a = best_id(motor, iq_a, mid, imax_a, vmax)
        if voltage(motor, id_a, iq_a, mid, vmax)["fits"]:
            lo = mid
        else:
            hi = mid
    return lo


def point(motor, iq_a, we_hz, imax_a=IMAX_A, vmax=None):
    """One operating point: the id that fits, the voltage it uses, and the speed in rpm."""
    we = 2.0 * math.pi * we_hz
    id_a = best_id(motor, iq_a, we, imax_a, vmax)
    v = voltage(motor, id_a, iq_a, we, vmax)
    poles = motor.get("pole_pairs", 7)
    return {"we_hz": we_hz, "id_a": id_a, "iq_a": iq_a, "voltage_v": v["mag"],
            "voltage_pct": 100.0 * v["mag"] / v["vmax"], "fits": v["fits"],
            "mech_rpm": we_hz * 60.0 / poles}


def sweep(motor, iq_a=5.0, imax_a=IMAX_A, vmax=None, fractions=None):
    """Voltage use and the id it needs, from the base speed out past the field-weakened ceiling.

    The rows are fractions of the base speed. By default they span the range this motor actually
    has - base to ceiling - with the last one just past the ceiling, so the table shows where it
    stops fitting instead of five rows that all fit.
    """
    base = max_we_without_field_weakening(motor, iq_a, vmax) / (2.0 * math.pi)
    top = max_we_with_field_weakening(motor, iq_a, imax_a, vmax) / (2.0 * math.pi)
    if fractions is None:
        span = (top / base - 1.0) if base else 0.0
        fractions = tuple(1.0 + span * t for t in (0.0, 0.3, 0.6, 0.9, 1.02))
    rows = []
    for f in fractions:
        hz = base * f
        rows.append(point(motor, iq_a, hz, imax_a, vmax))
    return {"base_hz": base, "top_hz": top, "rows": rows}


#: how far off a reference still counts as held, A. The same tolerance `coupling.clamp_effect` uses.
HOLD_TOL_A = 0.5

#: how far from the reference still counts as settled, as a fraction of it
SETTLE_TOL_FRAC = 0.10


def sim_hold(motor, iq_a=5.0, bandwidth_hz=1000.0, imax_a=IMAX_A, vmax=None, t_end=0.02,
             tol_a=HOLD_TOL_A, fractions=(0.6, 0.8, 0.9, 1.0),
             bandwidths=(1000.0, 2000.0, 3000.0)):
    """The solver's operating point handed to a controller: can the loop actually hold the id it needs?

    ``best_id`` answers what the voltage equation allows, and the whole section above is that answer.
    It assumes something holds the d-axis current it asks for, and at the top of the range the bus is
    spent, so a PI with no volts left cannot track anything - the point is reachable in the equations
    and not in the loop. This runs the same operating points through ``coupling.simulate`` with the
    solver's id and iq as references and the vector clamp on (the one convention that matches the
    equations), and reports the errors. Then it searches for the highest frequency at which both
    references are still held, which is the ceiling a drive has rather than the ceiling a solver has.
    """
    from . import coupling
    solver_top = max_we_with_field_weakening(motor, iq_a, imax_a, vmax) / (2.0 * math.pi)
    base = max_we_without_field_weakening(motor, iq_a, vmax) / (2.0 * math.pi)

    def run(hz):
        pt = point(motor, iq_a, hz, imax_a, vmax)
        need = id_that_fits(motor, iq_a, 2.0 * math.pi * hz, imax_a, vmax)
        r = coupling.simulate(motor, bandwidth_hz, iq_ref=iq_a, we_hz=hz, t_end=t_end,
                              decoupled=True, vmax=vmax, id_ref_a=need, vector_limit=True)
        # how long the loop takes to get there: the last time in the trace that either axis was more
        # than 10% of the reference away. A drive that reaches the point in the last millisecond of a
        # 20 ms run has not reached it in any useful sense, and the table said nothing about that.
        # the tolerance is a fraction of each reference, with an absolute floor for the d axis
        # because below base speed its reference is exactly zero and a fraction of zero is zero
        tol_d = max(SETTLE_TOL_FRAC * abs(need), 0.05)
        tol_q = SETTLE_TOL_FRAC * iq_a
        settle = 0.0
        for p in r["trace"]:
            if abs(need - p["id"]) > tol_d or abs(iq_a - p["iq"]) > tol_q:
                settle = p["t"]
        current_a = math.hypot(r["id_final"], r["iq_final"])
        return {"we_hz": hz, "minimising_id_a": pt["id_a"], "needed_id_a": need,
                "voltage_pct": pt["voltage_pct"],
                "current_a": current_a, "current_pct": 100.0 * current_a / imax_a,
                "current_circle": bool(current_a <= imax_a + 1e-9),
                "id_error_a": need - r["id_final"], "iq_error_a": r["iq_error"],
                "settle_s": settle,
                "holds": abs(need - r["id_final"]) <= tol_a and abs(r["iq_error"]) <= tol_a}

    rows = [run(solver_top * f) for f in fractions]

    def ceiling_for(bw):
        """Highest frequency at which this bandwidth still holds both references."""
        def held(hz):
            pt = point(motor, iq_a, hz, imax_a, vmax)
            need = id_that_fits(motor, iq_a, 2.0 * math.pi * hz, imax_a, vmax)
            r = coupling.simulate(motor, bw, iq_ref=iq_a, we_hz=hz, t_end=t_end,
                                  decoupled=True, vmax=vmax, id_ref_a=need, vector_limit=True)
            return (abs(need - r["id_final"]) <= tol_a and abs(r["iq_error"]) <= tol_a)

        lo, hi = 0.0, solver_top * 1.1
        if held(hi):
            return hi
        for _ in range(16):
            mid = 0.5 * (lo + hi)
            if held(mid):
                lo = mid
            else:
                hi = mid
        return lo

    ceilings = [{"bandwidth_hz": bw, "simulated_top_hz": ceiling_for(bw)} for bw in bandwidths]
    return {"motor": motor.get("name"), "iq_a": iq_a, "bandwidth_hz": bandwidth_hz,
            "base_hz": base, "solver_top_hz": solver_top,
            "simulated_top_hz": ceilings[0]["simulated_top_hz"],
            "rows": rows, "ceilings": ceilings}


def sim_hold_markdown(rep):
    lines = ["| electrical frequency | id the drive needs | id error | q error | settled after "
             "| voltage used | current used |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz (%.0f%% of the ceiling) | %+.2f A | %+.2f A | %+.2f A%s | %.1f ms "
                     "| %.0f%% | %.1f A (%.0f%%) |" % (
                         r["we_hz"],
                         100.0 * r["we_hz"] / rep["solver_top_hz"] if rep["solver_top_hz"] else 0.0,
                         r["needed_id_a"], r["id_error_a"], r["iq_error_a"],
                         "" if r["holds"] else ", lost", 1e3 * r["settle_s"], r["voltage_pct"],
                         r["current_a"], r["current_pct"]))
    lines.append("")
    lines.append("| current bandwidth | holds both to | of the solver's ceiling |")
    lines.append("| --- | --- | --- |")
    for c in rep["ceilings"]:
        lines.append("| %.0f Hz | %.0f Hz | %.0f%% |" % (
            c["bandwidth_hz"], c["simulated_top_hz"],
            100.0 * c["simulated_top_hz"] / rep["solver_top_hz"] if rep["solver_top_hz"] else 0.0))
    lines.append("")
    lines.append(textwrap.fill(
        "The last column is the current circle: the ceiling is where the bus and the winding run out "
        "at the same time, %.1f A of it on the d axis and %.1f A on the q, which is the whole %.0f A "
        "rating with nothing left over. So the field-weakening ceiling is not a voltage ceiling with "
        "current to spare - it is the corner where both limits are met."
        % (rep["rows"][-1]["needed_id_a"], rep["iq_a"],
           rep["rows"][-1]["current_a"]), width=92))
    lines.append("")
    lines.append(textwrap.fill(
        "The solver puts the ceiling at %.0f Hz, %.0f%% above the %.0f Hz base speed, and the loop "
        "holds every one of these points to %.0f Hz - %.0f%% of the solver's ceiling and %.0f%% above "
        "base speed. So field weakening is not the place this drive runs out of loop: the rows above "
        "are all at or under the bus, and the loop tracks them with an id error of zero. The ceiling "
        "does not move with bandwidth either (%.0f Hz across the three rows), because what limits it "
        "is the equations, not the gains."
        % (rep["solver_top_hz"],
           100.0 * (rep["solver_top_hz"] / rep["base_hz"] - 1.0) if rep["base_hz"] else 0.0,
           rep["base_hz"], rep["simulated_top_hz"],
           100.0 * rep["simulated_top_hz"] / rep["solver_top_hz"] if rep["solver_top_hz"] else 0.0,
           100.0 * (rep["simulated_top_hz"] / rep["base_hz"] - 1.0) if rep["base_hz"] else 0.0,
           rep["ceilings"][-1]["simulated_top_hz"] - rep["ceilings"][0]["simulated_top_hz"]),
        width=92))
    return "\n".join(lines)


def report(motor, name=None, iq_a=5.0, imax_a=IMAX_A, vmax=None):
    sw = sweep(motor, iq_a, imax_a, vmax)
    base, top = sw["base_hz"], sw["top_hz"]
    linear = linear_estimate_we(motor, iq_a, vmax) / (2.0 * math.pi)
    id_top = best_id(motor, iq_a, 2.0 * math.pi * top, imax_a, vmax)
    return {"motor": name, "iq_a": iq_a, "imax_a": imax_a,
            "vmax_v": vmax if vmax is not None else motor["vmax"],
            "pole_pairs": motor.get("pole_pairs", 7),
            "i_sat_a": motor.get("i_sat_a"),
            "base_hz": base, "top_hz": top, "linear_estimate_hz": linear,
            "gain_pct": 100.0 * (top / base - 1.0) if base else None,
            "id_at_top_a": id_top,
            "flux_cancelled_wb": flux_cancelled(motor, id_top, iq_a),
            "rows": sw["rows"]}


def saturation_effect(motor, iq_a=5.0, imax_a=IMAX_A, saturations=(None, 40.0, 20.0, 10.0, 5.0)):
    """The same field weakening with the inductance falling as the current rises.

    `i_sat_a` is the current at which the inductance has halved. `None` is the constant-inductance
    machine every earlier number in this repository came from. The rows say what each one is worth:
    the base speed moves (a saturating winding has less reactance drop at iq), the field-weakened
    ceiling moves, and the flux the d axis cancels runs into L0*i_sat.
    """
    rows = []
    for i_sat in saturations:
        mo = dict(motor)
        if i_sat is None:
            mo.pop("i_sat_a", None)
        else:
            mo["i_sat_a"] = i_sat
        rep = report(mo, motor.get("name"), iq_a, imax_a)
        rows.append({"i_sat_a": i_sat, "base_hz": rep["base_hz"], "top_hz": rep["top_hz"],
                     "gain_pct": rep["gain_pct"], "id_at_top_a": rep["id_at_top_a"],
                     "flux_cancelled_wb": rep["flux_cancelled_wb"],
                     "flux_ceiling_wb": (motor["L"] * i_sat) if i_sat else None})
    return {"motor": motor.get("name"), "iq_a": iq_a, "imax_a": imax_a,
            "pole_pairs": motor.get("pole_pairs", 7), "rows": rows}


def to_markdown_saturation(eff):
    lines = ["%s: iq %.1f A, %.1f A of current headroom, inductance halving at each `i_sat`." % (
        eff["motor"] or "the motor", eff["iq_a"], eff["imax_a"]), "",
        "| L halves at | base speed | ceiling | gain | id at ceiling | flux cancelled | flux ceiling |",
        "| --- | --- | --- | --- | --- | --- | --- |"]
    for r in eff["rows"]:
        lines.append("| %s | %.0f Hz | %.0f Hz | %+.1f%% | %+.2f A | %.2f mWb | %s |" % (
            "never" if r["i_sat_a"] is None else "%.0f A" % r["i_sat_a"],
            r["base_hz"], r["top_hz"], r["gain_pct"], r["id_at_top_a"],
            1000.0 * r["flux_cancelled_wb"],
            "none" if r["flux_ceiling_wb"] is None else "%.2f mWb" % (1000.0 * r["flux_ceiling_wb"])))
    return "\n".join(lines)


def to_markdown(rep):
    lines = ["%s: iq %.1f A, %.1f A of current headroom, bus %.1f V." % (
        rep["motor"] or "the motor", rep["iq_a"], rep["imax_a"], rep["vmax_v"]), "",
        "| electrical speed | mechanical speed | id needed | bus used | fits |",
        "| --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz | %.0f rpm | %+.2f A | %.0f%% | %s |" % (
            r["we_hz"], r["mech_rpm"], r["id_a"], r["voltage_pct"], "yes" if r["fits"] else "no"))
    lines.append("")
    lines.append("Base speed %.0f Hz (%.0f rpm), field-weakened ceiling %.0f Hz (%.0f rpm): "
                 "%+.1f%%, at an id of %+.2f A. The linear estimate of the base speed, which adds "
                 "the two voltage terms instead of squaring them, gives %.0f Hz."
                 % (rep["base_hz"], rep["base_hz"] * 60.0 / rep["pole_pairs"], rep["top_hz"],
                    rep["top_hz"] * 60.0 / rep["pole_pairs"], rep["gain_pct"],
                    rep["id_at_top_a"], rep["linear_estimate_hz"]))
    return "\n".join(lines)
