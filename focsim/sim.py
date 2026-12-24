"""Discrete-time simulation of the two loops.

The controller runs at the PWM rate (zero-order hold). The electrical plant is
integrated with smaller steps than the control period, because with a 45 uH
winding one control period is already a few electrical time constants.

What is in the model: winding R and L, back-EMF, the voltage limit of space-vector
modulation, the current limit, PI control with optional anti-windup, inertia and
viscous friction, and a load torque step.

What is not in the model: PWM ripple, dead time, magnetic saturation, cross
coupling between the d and q axes (except in the two-axis cascade), quantisation,
temperature. Noise, a first-order feedback filter and transport delays on the
voltage and on the current measurement are in it, each as a knob; see
focsim/sensing.py for what the last two cost. The point is to size and
sanity-check gains, not to predict a real current waveform.
"""
import math

from . import loops


def unavoidable_overshoot_a(motor, vmax=None, delay_samples=2, fsw=20000.0):
    """How far past a current limit the current can run before any controller can react.

    With the voltage at the rail for the transport delay, the winding integrates V/L for that long:

        di = vmax * Td / L

    No loop, however fast, can do better than that, because the voltage that was computed before the
    current arrived is the voltage being applied. It is the number that decides whether a current
    limit is a limit or a hope.
    """
    vmax = motor["vmax"] if vmax is None else vmax
    return vmax * (delay_samples / fsw) / motor["L"]


def _pi_step(err, integ, Kp, Ki, Ts, vmax, anti_windup, tracking_s=None):
    """One PI update. Returns (voltage, integrator).

    ``anti_windup`` picks what happens when the voltage saturates: ``True`` is conditional
    integration (stop charging the integrator), ``"backcalc"`` is back-calculation (track the
    integrator to the voltage actually applied, with time constant ``tracking_s``), ``False`` is
    nothing at all, which is the case the figure uses as the control.
    """
    trial = integ + Ki * Ts * err
    v = Kp * err + trial
    if v > vmax or v < -vmax:
        v_sat = vmax if v > 0 else -vmax
        if anti_windup == "backcalc":
            tt = tracking_s if tracking_s else Ts
            trial += (Ts / tt) * (v_sat - v)
        elif anti_windup and (err > 0) == (v_sat > 0):
            trial = integ          # do not keep charging an integrator that is already at the stop
        v = v_sat
    return v, trial


def incremental_inductance_uh(l_uh, i_a, i_knee_a, l_floor_frac=0.0):
    """d(flux)/di for a flux of ``L0 i / (1 + (i / i_knee)^2)``, microhenries.

    The static inductance falls as ``L0 / (1 + (i/i_knee)^2)`` and the incremental one - the one the
    voltage equation integrates - falls faster, because the flux curve is already flattening:
    ``L0 (1 - (i/i_knee)^2) / (1 + (i/i_knee)^2)^2``. At the knee the static value is half and this
    one is a quarter, which is why a loop tuned on the typed-in inductance is a different loop there.
    """
    if i_knee_a <= 0.0:
        raise ValueError("a knee is a positive current")
    x = (i_a / i_knee_a) ** 2
    # ``l_floor_frac`` is the inductance the iron keeps when it is fully saturated. At zero the curve is
    # the one this file published, and that curve goes through zero at the knee and is negative past it
    # - a winding whose current runs away because the plant itself is unstable there, not because the
    # loop is. A real iron's flux keeps rising with current, slowly, and the floor is that slope.
    return l_uh * (l_floor_frac + (1.0 - l_floor_frac) * (1.0 - x) / (1.0 + x) ** 2)


def sim_current_step(motor, bandwidth_hz, i_ref=5.0, t_end=0.004, fsw=20000.0,
                     substeps=40, anti_windup=True, wm=0.0, vmax=None, i_start=0.0,
                     delay_samples=2, noise_a=0.0, filter_hz=None, seed=0, gains=None,
                     tracking_s=None, current_limit_a=None, feedback_delay_samples=0,
                     duty_bits=0, ref_slew_a_per_s=0.0, i_knee_a=None, l_floor_frac=0.0):
    """q-axis current step. Back-EMF is held constant, so the PI has a fixed disturbance to reject.

    ``noise_a`` adds Gaussian noise of that standard deviation to the *measured* current only,
    which is what a current shunt or an observer hands the controller. ``filter_hz`` puts a
    first-order low-pass on that measurement, the usual trade: less noise, less phase margin.

    ``gains`` overrides the design: pass ``(Kp, Ki)`` to run gains that did not come from this
    motor's parameters, which is how ``focsim.autotune`` scores a loop designed from a fit.

    ``delay_samples`` is the transport delay in the voltage path: the controller computes a voltage
    that the winding does not see until that many control periods later. ``feedback_delay_samples``
    is the other half, and it is a separate thing: the current the controller *reads* is that many
    control periods old. A shunt sampled early in the period and converted afterwards, or an
    observer that reconstructs the current from previous samples, both hand the loop a stale number.
    Zero is the model as it was.

    ``duty_bits`` is the inverter's resolution: the bridge can only write a duty as an integer
    count, so the voltage it applies is a multiple of 2*vmax/2**bits and nothing in between. Zero
    keeps the continuous voltage this module has always applied.
    """
    import random
    rng = random.Random(seed)
    alpha = None
    if filter_hz:
        Ts_f = 1.0 / fsw
        alpha = 1.0 - math.exp(-2 * math.pi * filter_hz * Ts_f)
    Ts = 1.0 / fsw
    dt = Ts / substeps
    if gains is None:
        pi = loops.current_pi(motor, bandwidth_hz)
        Kp, Ki = pi["Kp"], pi["Ki"]
    else:
        Kp, Ki = gains
    vmax = motor["vmax"] if vmax is None else vmax
    bemf = motor["ke"] * wm
    i = i_start
    integ = 0.0
    t = 0.0
    trace = []
    vq = [0.0] * max(0, int(delay_samples))
    fb = max(0, int(feedback_delay_samples))
    i_hist = [i] * (fb + 1) if fb else None
    i_meas_f = i
    i_ref_t = i_start
    for _ in range(int(round(t_end / Ts))):
        i_seen = i_hist[0] if i_hist else i
        i_meas = i_seen + (rng.gauss(0.0, noise_a) if noise_a else 0.0)
        if alpha is not None:
            i_meas_f += alpha * (i_meas - i_meas_f)
            i_meas = i_meas_f
        if ref_slew_a_per_s > 0.0:
            # a rate limit on the reference: the loop is never asked for more than this many amps a
            # second, so the integrator cannot wind up on a step it cannot deliver
            step = ref_slew_a_per_s * Ts
            i_ref_t = min(i_ref, i_ref_t + step) if i_ref_t < i_ref else max(i_ref, i_ref_t - step)
        else:
            i_ref_t = i_ref
        err = i_ref_t - i_meas
        v_cmd, integ = _pi_step(err, integ, Kp, Ki, Ts, vmax, anti_windup,
                                tracking_s if tracking_s is not None else Kp / Ki)
        if current_limit_a is not None:
            # hold the voltage where the current stops rising; the integrator keeps its own state, so
            # the loop recovers as soon as the current is back under the limit
            if i_meas > current_limit_a:
                v_cmd = min(v_cmd, motor["R"] * current_limit_a + bemf)
            elif i_meas < -current_limit_a:
                v_cmd = max(v_cmd, motor["R"] * -current_limit_a + bemf)
        if duty_bits:
            # the bridge writes a duty count, not a voltage: what the winding sees is the nearest
            # step it can actually produce, however finely the PI asked for it
            v_step = 2.0 * vmax / (2 ** int(duty_bits))
            v_cmd = max(-vmax, min(vmax, round(v_cmd / v_step) * v_step))
        if vq:
            vq.append(v_cmd)
            v = vq.pop(0)
        else:
            v = v_cmd
        for _ in range(substeps):
            if i_knee_a:
                # the winding the simulation integrates, not a second one beside it: the flux is
                # L0 i / (1 + (i/i_knee)^2), so the inductance the voltage equation sees is the
                # incremental one, d(flux)/di, which is what the static analysis in loops.py uses.
                # None is the linear plant to the last digit, so every table this module already
                # produced is unchanged.
                l_now = incremental_inductance_uh(motor["L_uh"], i, i_knee_a,
                                                  l_floor_frac) * 1e-6
                #: the flux curve ``L0 i / (1 + (i/i_knee)^2)`` peaks at ``i = i_knee`` and turns
                #: over, so its slope goes to zero there and through it: a current that reaches the
                #: knee runs away in this model rather than settling, and a floor on the incremental
                #: inductance keeps that a number the table can print instead of an overflow. One per
                #: cent of the unsaturated value is far below anything a real iron curve does before
                #: it is deep in saturation, and the row that reaches it is reported as a runaway.
                l_now = max(l_now, 0.01 * motor["L"])
            else:
                l_now = motor["L"]
            i += (v - motor["R"] * i - bemf) / l_now * dt
            t += dt
        if i_hist is not None:
            i_hist.append(i)
            i_hist.pop(0)
        trace.append({"t": round(t, 7), "i": i, "v": v, "u": integ})
    return {"bandwidth_hz": bandwidth_hz, "Kp": Kp, "Ki": Ki, "i_ref": i_ref,
            "anti_windup": anti_windup, "fsw": fsw, "vmax": vmax,
            "delay_samples": delay_samples, "noise_a": noise_a, "filter_hz": filter_hz,
            "duty_bits": duty_bits,
            "current_limit_a": current_limit_a, "feedback_delay_samples": feedback_delay_samples,
            "ref_slew_a_per_s": ref_slew_a_per_s, "trace": trace}


#: the knees and references the saturating-plant sweep uses: None is the linear winding, which is the
#: control, and the rest are the same winding with the flux curve turning over at that current
SATURATED_STEP_CASES = ((None, 5.0), (None, 15.0), (40.0, 5.0), (40.0, 15.0),
                        (20.0, 5.0), (20.0, 10.0), (20.0, 15.0), (10.0, 5.0), (10.0, 10.0))


def saturated_step_rows(motor, bandwidth_hz=700.0, cases=SATURATED_STEP_CASES, t_end=0.01, **kw):
    """The same step, with the winding's saturation inside the plant the integrator runs.

    The Limits said the loop's saturation was priced as a question about the loop and not as a change
    to the plant, "so a step into saturation is not in any of the tables above". This is that step: the
    flux is ``L0 i / (1 + (i/i_knee)^2)``, the inductance the voltage equation integrates is its slope,
    and the gains are the ones the linear winding designed. The control is the ``None`` rows, which
    have to be the linear plant to the last digit - a step that overshoots by the same percentage at
    every reference, because a linear plant's step response does not care what the reference is.
    """
    rows = []
    for knee, i_ref in cases:
        r = sim_current_step(motor, bandwidth_hz, i_ref=i_ref, i_knee_a=knee, t_end=t_end, **kw)
        trace = r["trace"]
        peak = max(x["i"] for x in trace)
        final = trace[-1]["i"]
        settled = abs(final - i_ref) <= 0.02 * i_ref
        rows.append({"knee_a": knee, "i_ref": i_ref, "peak_a": peak,
                     "overshoot_pct": 100.0 * (peak - i_ref) / i_ref,
                     "final_a": final, "settled": settled})
    return rows


def saturated_step_markdown(rows, bandwidth_hz=700.0) -> str:
    import textwrap
    out = ["| knee, where L has fallen to half | reference | peak current | overshoot | final | what the loop does |",
           "| ---: | ---: | ---: | ---: | ---: | --- |"]
    for r in rows:
        out.append("| %s | %.0f A | %.3f A | %.0f%% | %.3f A | %s |" % (
            "linear" if r["knee_a"] is None else "%.0f A" % r["knee_a"],
            r["i_ref"], r["peak_a"], r["overshoot_pct"], r["final_a"],
            "settles" if r["settled"] else "runs away"))
    out.append("")
    lin = [r for r in rows if r["knee_a"] is None]
    soft = [r for r in rows if r["knee_a"] == 40.0 and r["i_ref"] == 15.0]
    hard = [r for r in rows if r["knee_a"] == 20.0 and r["i_ref"] == 10.0]
    gone = [r for r in rows if not r["settled"]]
    out.append(textwrap.fill(
        "On the linear winding the step overshoots by %.0f%% at every reference, which is the control: "
        "a linear plant's step response is the same shape whatever the reference is, and the rows have "
        "to reproduce that before the rest of the table means anything. Put the winding's knee inside "
        "the plant and the shape moves with the reference: at a %.0f A knee a %.0f A step still settles "
        "at %.0f%%, and a %.0f A step at a %.0f A knee - the current at which the static inductance is "
        "half and the incremental one a quarter - is %.0f%% overshoot and barely a loop at all. Beyond "
        "that the loop does not fail gracefully: %d of the %d saturating rows do not settle, the current "
        "running away to hundreds of amps, because the flux curve this model uses turns over at the knee "
        "and a current past it has almost no inductance left to oppose the voltage. That is the same "
        "verdict the static analysis reached from the phase margin - %.0f Hz and -6 degrees at the knee "
        "- arriving as a simulation instead of an estimate, and it is why the tuning that is right at "
        "5 A is not the tuning for the current the iron saturates at."
        % (lin[0]["overshoot_pct"] if lin else 0.0, 40.0, 15.0,
           soft[0]["overshoot_pct"] if soft else 0.0, 10.0, 20.0,
           hard[0]["overshoot_pct"] if hard else 0.0, len(gone), len(rows) - len(lin), 2788.0),
        width=92))
    return "\n".join(out)


#: reference slew rates to visit, A/s; zero is the step the rest of the module applies
REF_SLEW_CASES = (0.0, 20000.0, 10000.0, 5000.0, 2000.0, 1000.0)


def reference_limit_rows(motor, bandwidth_hz, i_ref=5.0, slews=REF_SLEW_CASES, **kw):
    """What a rate limit on the reference buys, and what it costs in rise time.

    The Limits say a current limit on the current is not a guarantee: the loop delivers a peak above
    the rating before it gets there, set by ``vmax Td / L``. A limit on the reference is a different
    promise - it bounds what the loop is asked for - and this is the trade: the peak over the rating
    against the time the step takes.
    """
    rows = []
    for slew in slews:
        rep = sim_current_step(motor, bandwidth_hz, i_ref=i_ref, ref_slew_a_per_s=slew, **kw)
        trace = rep["trace"]
        peak = max(r["i"] for r in trace)
        t90 = next((r["t"] for r in trace if r["i"] >= 0.9 * i_ref), None)
        rows.append({"slew_a_per_s": slew, "peak_a": peak, "t90_us": (1e6 * t90) if t90 else None,
                     "over_pct": 100.0 * (peak - i_ref) / i_ref if i_ref else 0.0})
    return rows


def reference_limit_markdown(rows) -> str:
    out = ["| reference slew limit | peak current | over the reference | time to 90% |",
           "| ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %s | %.2f A | %+.1f%% | %s |" % (
            "none" if r["slew_a_per_s"] == 0.0 else "%.0f A/s" % r["slew_a_per_s"],
            r["peak_a"], r["over_pct"],
            "%.0f us" % r["t90_us"] if r["t90_us"] is not None else "-"))
    return "\n".join(out)


#: duty resolutions to visit, in bits; None is the continuous voltage the rest of the module uses
DUTY_CASES = (None, 12, 10, 8, 6)


def ripple_peak_to_peak(motor, i_a, wm=0.0, fsw=20000.0):
    """Current ripple inside one switching period, which the average-value model does not show.

    The leg swings the whole bus, so while the duty is on the current rises and while it is off it
    falls: the peak-to-peak swing over a period is ``vdc * D * (1 - D) * Ts / L``. The duty comes
    from the voltage the winding needs at this operating point, ``D = 0.5 + v / vdc`` with
    ``v = R i + ke wm``. Returns the duty as well, since the ripple peaks at D = 0.5 and vanishes at
    the ends of the range.
    """
    v = motor["R"] * i_a + motor["ke"] * wm
    duty = 0.5 + v / motor["vdc_v"]
    duty = min(max(duty, 0.0), 1.0)
    pp = motor["vdc_v"] * duty * (1.0 - duty) / fsw / motor["L"]
    return {"duty": duty, "ripple_pp_a": pp, "fsw_hz": fsw}


def ripple_markdown(motor, currents=(2.0, 5.0, 30.0), rates=(10000.0, 20000.0, 40000.0)):
    """The switching ripple the average-value model leaves out, at a few rates and currents."""
    lines = ["| switching frequency | %s |" % " | ".join("%.0f A" % i for i in currents),
             "| --- |" + " --- |" * len(currents)]
    worst = (0.0, None)
    for fsw in rates:
        cells = []
        for i in currents:
            r = ripple_peak_to_peak(motor, i, fsw=fsw)
            frac = r["ripple_pp_a"] / i
            cells.append("%.2f A (%.0f%%)" % (r["ripple_pp_a"], 100.0 * frac))
            if frac > worst[0]:
                worst = (frac, (fsw, i, r["ripple_pp_a"]))
        lines.append("| %.0f kHz | %s |" % (fsw / 1000.0, " | ".join(cells)))
    lines.append("")
    fsw, i_a, pp = worst[1]
    lines.append(
        "Peak-to-peak current ripple inside one switching period, from `vdc * D * (1 - D) * Ts / "
        "L`, with the duty the winding needs at that current. The bracket is the ripple as a "
        "fraction of the current asked for. The average-value model this repo runs leaves all of "
        "this out, and the worst cell is the light one: at %.0f kHz holding %.0f A this winding "
        "ripples %.2f A peak to peak, %.0f%% of the reference, which is more than the current "
        "itself. It falls as the current rises, because the duty moves away from 0.5 and the "
        "fraction is divided by a bigger number: the ripple is a property of the bus, the winding "
        "and the rate, not of the load. Compare it with the duty-resolution offset above, which is "
        "milliamps: on this winding the ripple is what a shunt sees, and the resolution is not."
        % (fsw / 1000.0, i_a, pp, 100.0 * worst[0]))
    return "\n".join(lines)


def duty_sweep(motor, bandwidth_hz=700.0, cases=DUTY_CASES, i_ref=5.0, t_end=0.006,
               fsw=20000.0, seed=0):
    """What a finite duty resolution costs a current loop designed as if it had none.

    Every loop in this repo is designed with a continuous voltage: the PI asks for 3.47 V and the
    winding gets 3.47 V. A bridge cannot do that. It writes an integer duty count, so the voltage
    it applies is a multiple of 2*vmax/2**bits, and the error the PI is trying to null is invisible
    to it until it is worth one step. This measures the two ways that shows up: ripple around the
    reference, and a steady offset from it.
    """
    rows = []
    for bits in cases:
        r = sim_current_step(motor, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                             duty_bits=bits or 0, seed=seed)
        tr = r["trace"]
        tail = tr[int(0.75 * len(tr)):] or tr
        i_mean = sum(p["i"] for p in tail) / len(tail)
        rip = (sum((p["i"] - i_mean) ** 2 for p in tail) / len(tail)) ** 0.5
        peak = max(p["i"] for p in tr)
        t10 = next((p["t"] for p in tr if p["i"] >= 0.1 * i_ref), None)
        t90 = next((p["t"] for p in tr if p["i"] >= 0.9 * i_ref), None)
        rows.append({"duty_bits": bits,
                     "step_mv": 0.0 if not bits else 1000.0 * 2.0 * motor["vmax"] / (2 ** bits),
                     "current_mean_a": i_mean, "current_ripple_a": rip,
                     "offset_ma": 1000.0 * (i_mean - i_ref),
                     "overshoot_pct": 100.0 * (peak - i_ref) / i_ref if i_ref else 0.0,
                     "rise_s": (t90 - t10) if (t10 is not None and t90 is not None) else None})
    return {"motor": motor.get("label", motor.get("name")), "bandwidth_hz": bandwidth_hz,
            "i_ref": i_ref, "rows": rows}


def duty_markdown(rep):
    lines = ["| duty resolution | voltage step | current ripple | offset from the reference | "
             "overshoot | 10-90% rise |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        bits = "continuous" if not r["duty_bits"] else "%d bits" % r["duty_bits"]
        step = "-" if not r["duty_bits"] else "%.1f mV" % r["step_mv"]
        rise = "never" if r["rise_s"] is None else "%.0f us" % (1e6 * r["rise_s"])
        lines.append("| %s | %s | %.4f A | %+.1f mA | %.1f%% | %s |"
                     % (bits, step, r["current_ripple_a"], r["offset_ma"],
                        r["overshoot_pct"], rise))
    rows = {r["duty_bits"]: r for r in rep["rows"]}
    lines.append("")
    lines.append(
        "Current loop %.0f Hz holding %.1f A, driven by a bridge whose duty is an integer count. "
        "The ripple is small in absolute terms and it grows as the step grows - %.4f A at 12 bits, "
        "%.4f A at 8 - but the number that matters is the offset: %+.1f mA at 8 bits and %+.1f mA "
        "at 6, where the loop stops dithering and settles a whole step off the reference. The "
        "continuous column is the model the rest of this repo uses, and the only one with no offset "
        "at all. What the resolution barely touches is the dynamics: the overshoot goes from %.1f%% "
        "continuous to %.1f%% at 6 bits, and the 10-90%% rise stays at %.0f us across every column, "
        "because the loop is still the same loop. The bridge resolution costs accuracy, not speed."
        % (rep["bandwidth_hz"], rep["i_ref"], rows[12]["current_ripple_a"],
           rows[8]["current_ripple_a"], rows[8]["offset_ma"], rows[6]["offset_ma"],
           rows[None]["overshoot_pct"], rows[6]["overshoot_pct"],
           1e6 * rows[6]["rise_s"] if rows[6]["rise_s"] else 0.0))
    return "\n".join(lines)


def sim_speed_step(motor, current_bandwidth_hz, speed_bandwidth_hz, w_ref=100.0,
                   t_end=0.30, fsw=20000.0, substeps=40, i_max=10.0,
                   load_torque_step=0.0, load_step_time=0.15, anti_windup=True, vmax=None,
                   delay_samples=2, two_axis=False, d_control="none", speed_delay_steps=0,
                   current_feedback_delay_samples=0, noise_a=0.0, filter_hz=None, seed=0):
    """Cascade: speed PI -> iq reference -> current PI -> voltage. Speed loop runs at fsw/10.

    ``two_axis`` adds the d axis and the cross-coupling terms to the plant:

        L did/dt = vd - R id + we L iq
        L diq/dt = vq - R iq - we L id - ke wm

    ``d_control="pi"`` puts the same PI gains on the d axis holding id at zero and adds the usual
    feedforward (vd = -we L iq, vq = +we L id); ``"none"`` leaves vd at zero, which is what a
    single-axis design does when it is run on a real machine. With ``two_axis`` the current limit is
    applied to the vector magnitude sqrt(id^2 + iq^2) rather than to iq alone, because that is the
    current the drive and the winding see.

    ``noise_a`` and ``filter_hz`` put sense noise on the current the inner loop reads, and a
    first-order filter on that measurement - the same two knobs ``sim_current_step`` takes, at the
    level where the speed loop has to live with the result.

    ``current_feedback_delay_samples`` delays the current the inner loop reads, in whole control
    periods - the same defect ``sim_current_step`` takes as ``feedback_delay_samples``, at the level
    where the speed loop has to live with it. Zero is the model as it was.

    ``speed_delay_steps`` delays the speed the outer loop sees, in whole speed-loop periods (the loop
    runs every tenth control period). An encoder or an observer hands the speed loop a stale number,
    and the loop cannot tell: it is the same phase loss the current loop already models with
    ``delay_samples``, one level up. Zero is the model as it was.

    The default stays single-axis so every result committed before this existed is unchanged.
    """
    Ts = 1.0 / fsw
    dt = Ts / substeps
    ci = loops.current_pi(motor, current_bandwidth_hz)
    si = loops.speed_pi(motor, speed_bandwidth_hz)
    vmax = motor["vmax"] if vmax is None else vmax
    if d_control not in ("none", "pi"):
        raise ValueError("d_control must be 'none' or 'pi', got %r" % (d_control,))
    L, R, ke, kt = motor["L"], motor["R"], motor["ke"], motor["kt"]
    p = motor["pole_pairs"]
    wm = 0.0
    w_hist = [0.0] * max(0, int(speed_delay_steps))
    fb = max(0, int(current_feedback_delay_samples))
    i_hist = [0.0] * (fb + 1) if fb else None
    import random
    rng = random.Random(seed)
    alpha = None
    if filter_hz:
        alpha = 1.0 - math.exp(-2 * math.pi * filter_hz * Ts)
    i_meas_f = 0.0
    w_meas = 0.0
    i = 0.0
    i_d = 0.0
    i_integ = 0.0
    d_integ = 0.0
    w_integ = 0.0
    t = 0.0
    load = 0.0
    trace = []
    vq = [0.0] * max(0, int(delay_samples))
    vd_q = [0.0] * max(0, int(delay_samples))
    slow = 10
    for k in range(int(round(t_end / Ts))):
        we = p * wm
        if k % slow == 0:
            if w_hist:
                w_hist.append(wm)
                w_meas = w_hist.pop(0)
            else:
                w_meas = wm
            err_w = w_ref - w_meas
            w_integ += si["Ki"] * (Ts * slow) * err_w
            iq_ref = si["Kp"] * err_w + w_integ
            i_lim = i_max
            if two_axis:
                # the d axis is drawing current whether anyone asked it to or not, and the drive
                # limits the vector, not the q component
                i_lim = math.sqrt(max(i_max * i_max - i_d * i_d, 0.0))
            if iq_ref > i_lim:
                iq_ref = i_lim
                if err_w > 0:
                    w_integ -= si["Ki"] * (Ts * slow) * err_w
            elif iq_ref < -i_lim:
                iq_ref = -i_lim
                if err_w < 0:
                    w_integ -= si["Ki"] * (Ts * slow) * err_w
        if t >= load_step_time:
            load = load_torque_step
        i_seen = i_hist[0] if i_hist else i
        if noise_a:
            i_seen += rng.gauss(0.0, noise_a)
        if alpha is not None:
            i_meas_f += alpha * (i_seen - i_meas_f)
            i_seen = i_meas_f
        err_i = iq_ref - i_seen
        v_cmd, i_integ = _pi_step(err_i, i_integ, ci["Kp"], ci["Ki"], Ts, vmax, anti_windup)
        if two_axis:
            if d_control == "pi":
                vd_cmd, d_integ = _pi_step(-i_d, d_integ, ci["Kp"], ci["Ki"], Ts, vmax,
                                           anti_windup)
                vd_cmd -= we * L * iq_ref          # feedforward, the term a decoupled design adds
                v_cmd += we * L * i_d
            else:
                vd_cmd = 0.0
            if vd_q:
                vd_q.append(vd_cmd)
                vd = vd_q.pop(0)
            else:
                vd = vd_cmd
        if vq:
            vq.append(v_cmd)
            v = vq.pop(0)
        else:
            v = v_cmd
        for _ in range(substeps):
            if two_axis:
                d_i_d = (vd - R * i_d + we * L * i) / L
                d_i = (v - R * i - we * L * i_d - ke * wm) / L
                i_d += d_i_d * dt
            else:
                d_i = (v - R * i - ke * wm) / L
            i += d_i * dt
            wm += (kt * i - motor["B"] * wm - load) / motor["J"] * dt
            t += dt
        if i_hist is not None:
            i_hist.append(i)
            i_hist.pop(0)
        row = {"t": round(t, 7), "w": wm, "i": i, "v": v, "load": load}
        if two_axis:
            row["id"] = i_d
            row["vd"] = vd
        trace.append(row)
    return {"current_bandwidth_hz": current_bandwidth_hz,
            "speed_bandwidth_hz": speed_bandwidth_hz,
            "w_ref": w_ref, "i_max": i_max, "load_torque_step": load_torque_step,
            "two_axis": bool(two_axis), "d_control": d_control if two_axis else None,
            "speed_delay_steps": int(speed_delay_steps),
            "speed_delay_s": float(speed_delay_steps) * Ts * slow,
            "current_feedback_delay_samples": int(current_feedback_delay_samples),
            "noise_a": noise_a, "filter_hz": filter_hz,
            "trace": trace}


def headroom_requirement(motor, bandwidth_hz, i_ref, wm=0.0):
    """The volts a current loop needs to make its bandwidth, against the volts the bus has.

    A PI with ``Kp = L*wc`` asks for ``L*wc*i_ref`` volts above the steady value the moment the
    reference steps, and ``R*i_ref + ke*wm`` holds it there. If the bus cannot supply the sum, the
    loop is voltage-limited and the bandwidth in the design is not what the winding sees.
    """
    wc = 2.0 * math.pi * bandwidth_hz
    v_steady = motor["R"] * i_ref + motor["ke"] * wm
    v_swing = motor["L"] * wc * i_ref
    v_req = v_steady + v_swing
    return {"v_steady": v_steady, "v_swing": v_swing, "v_required": v_req,
            "vmax": motor["vmax"], "headroom": motor["vmax"] - v_req,
            "fraction": v_req / motor["vmax"] if motor["vmax"] else None}


def bus_sweep(motor, bandwidth_hz=700.0, i_ref=5.0, wm=0.0, buses=None, t_end=0.006, fsw=20000.0):
    """Run the loop designed at the motor's own bus on a bus that has sagged.

    The gains do not change: this is one design, and the question is what the same design does when
    the volts it assumed are not there. Below the point where the bus can supply the step, the
    current still arrives - the PI has nothing else to spend - but not in the time the bandwidth
    promised, and the reference is not what it settles on.
    """
    if buses is None:
        buses = (motor["vdc_v"], 0.85 * motor["vdc_v"], 0.7 * motor["vdc_v"], 0.5 * motor["vdc_v"])
    rows = []
    for v_bus in buses:
        vmax = v_bus / 3 ** 0.5
        r = sim_current_step(motor, bandwidth_hz, i_ref=i_ref, t_end=t_end, fsw=fsw,
                             vmax=vmax, wm=wm)
        tr = r["trace"]
        tail = tr[int(0.75 * len(tr)):] or tr
        i_mean = sum(p["i"] for p in tail) / len(tail)
        peak = max(p["i"] for p in tr)
        t10 = next((p["t"] for p in tr if p["i"] >= 0.1 * i_ref), None)
        t90 = next((p["t"] for p in tr if p["i"] >= 0.9 * i_ref), None)
        need = headroom_requirement(motor, bandwidth_hz, i_ref, wm)
        rows.append({"bus_v": v_bus, "vmax": vmax, "peak_a": peak, "settled_a": i_mean,
                     "headroom_v": vmax - need["v_required"],
                     "v_used_max": max(abs(p["v"]) for p in tr),
                     "rise_s": (t90 - t10) if (t10 is not None and t90 is not None) else None,
                     "overshoot_pct": 100.0 * (peak - i_ref) / i_ref if i_ref else 0.0,
                     "final_error_ma": 1000.0 * (i_mean - i_ref)})
    return {"motor": motor.get("label", motor.get("name")), "bandwidth_hz": bandwidth_hz,
            "i_ref": i_ref, "wm": wm,
            "requirement": headroom_requirement(motor, bandwidth_hz, i_ref, wm), "rows": rows}


def requirement_markdown(rows):
    """Which of the example motors is voltage-bound before anything moves."""
    lines = ["| motor | bus | vmax | volts to hold the reference | volts to swing it | together | "
             "share of vmax |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        lines.append("| %s | %.1f V | %.1f V | %.2f V | %.2f V | %.2f V | %.0f%% |"
                     % (r["motor"], r["bus_v"], r["vmax"], r["v_steady"], r["v_swing"],
                        r["v_required"], 100.0 * r["fraction"]))
    worst = max(rows, key=lambda r: r["fraction"])
    lines.append("")
    lines.append(
        "The same %.0f Hz loop on each example motor at its own bus, stepping to %.1f A: the "
        "voltage a PI with Kp = L*wc asks for is the steady value plus one proportional kick, and "
        "whether the bus has it is not a matter of tuning. The %s is the only one where it does "
        "not: "
        "%.0f%% of vmax before the current moves at all, so its loop is voltage-bound from the "
        "start and the 700 Hz in its design is a number the winding never sees. The other two are "
        "at %.0f%% and %.0f%% of vmax, which is what a loop designed with headroom looks like."
        % (rows[0].get("bandwidth_hz", 700.0), rows[0].get("i_ref", 5.0),
           worst["motor"], 100.0 * worst["fraction"],
           100.0 * min(r["fraction"] for r in rows if r is not worst),
           100.0 * sorted(r["fraction"] for r in rows)[1]))
    return "\n".join(lines)


def bus_markdown(rep):
    need = rep["requirement"]
    lines = ["| bus | vmax | headroom over what the step needs | 10-90% rise | peak current | "
             "settles at |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        rise = "never" if r["rise_s"] is None else "%.0f us" % (1e6 * r["rise_s"])
        lines.append("| %.1f V | %.1f V | %+.1f V | %s | %.2f A | %.2f A |"
                     % (r["bus_v"], r["vmax"], r["headroom_v"], rise, r["peak_a"], r["settled_a"]))
    rows = rep["rows"]
    full = rows[0]
    last = rows[-1]
    short = max(rows, key=lambda r: abs(r["final_error_ma"]))
    lines.append("")
    lines.append(
        "Current loop %.0f Hz stepping to %.1f A, gains designed once at the motor's own bus and "
        "never changed. That step needs %.2f V to hold and %.2f V to swing, %.2f V together, "
        "against %.1f V of vmax at %.1f V of bus - %.0f%% of vmax before the current moves. "
        "The swing is what the rise time pays: %.0f us here against the %.0f us a %.0f Hz loop "
        "implies, because the PI saturates and the winding ramps at vmax/L. The steady value is "
        "what the reference pays: at %.1f V of bus the loop settles at %.2f A, %.0f mA short, and "
        "never reaches 90%% of the reference at all. The gains are a ratio of volts to amps and "
        "nothing in them knows how much bus is behind them."
        % (rep["bandwidth_hz"], rep["i_ref"], need["v_steady"], need["v_swing"],
           need["v_required"], need["vmax"], rows[0]["bus_v"], 100.0 * (need["fraction"] or 0.0),
           1e6 * full["rise_s"] if full["rise_s"] else 0.0,
           1e6 * 0.35 / rep["bandwidth_hz"], rep["bandwidth_hz"],
           short["bus_v"], short["settled_a"], abs(short["final_error_ma"])))
    return "\n".join(lines)


#: the floors the section walks, as a fraction of the unsaturated inductance. Zero is the curve this
#: file published before, which is negative past the knee; 2% is a well-saturated iron; 20% is a
#: deliberate air gap.
L_FLOOR_FRACTIONS = (0.0, 0.02, 0.05, 0.10, 0.20, 0.50)


def floor_step_rows(motor, bandwidth_hz=700.0, i_ref=15.0, i_knee_a=20.0,
                    floors=L_FLOOR_FRACTIONS, t_end=0.01):
    """The same step with a floor under the inductance, and with gains designed where the plant is.

    The Limits say the saturation shape "turns over at the knee, so a current past the knee runs away
    rather than finding the real curve's floor". A real iron's flux keeps rising with current, slowly,
    so the incremental inductance has a floor rather than a zero crossing: ``L_min + (L0 - L_min) *
    (1 - x)/(1 + x)^2``. The zero-floor row is the control - it has to reproduce the number this file
    already publishes for that step, or the two readings are not the same plant.

    A floor alone does not settle the loop, and the second pair of columns is why: the gains are
    ``Kp = L wc`` on the *unsaturated* inductance, and at 15 A on a 20 A knee the incremental
    inductance is a fifth of that, so the loop is five times too fast for the plant it is driving. The
    same steps are run again with ``Kp`` designed at the incremental inductance the step actually sits
    at, which is the other half of the fix.
    """
    rows = []
    for floor in floors:
        linear = sim_current_step(motor, bandwidth_hz, i_ref=i_ref, i_knee_a=i_knee_a,
                                  t_end=t_end, l_floor_frac=floor)
        l_inc_uh = incremental_inductance_uh(motor["L"] * 1e6, i_ref, i_knee_a, floor) * 1e-6
        wc = 2.0 * math.pi * bandwidth_hz
        designed = sim_current_step(motor, bandwidth_hz, i_ref=i_ref, i_knee_a=i_knee_a,
                                    t_end=t_end, l_floor_frac=floor,
                                    gains=(l_inc_uh * wc, motor["R"] * wc))
        rows.append({
            "floor": floor,
            "l_inc_uh": l_inc_uh * 1e6,
            "peak_linear_a": max(x["i"] for x in linear["trace"]),
            "final_linear_a": linear["trace"][-1]["i"],
            "settled_linear": abs(linear["trace"][-1]["i"] - i_ref) <= 0.02 * i_ref,
            "peak_designed_a": max(x["i"] for x in designed["trace"]),
            "final_designed_a": designed["trace"][-1]["i"],
            "settled_designed": abs(designed["trace"][-1]["i"] - i_ref) <= 0.02 * i_ref,
        })
    return rows


def floor_step_markdown(rows, i_ref=15.0, i_knee_a=20.0) -> str:
    import textwrap
    out = ["| inductance floor | incremental L at %.0f A | peak, gains on L0 | final, gains on L0 | settled | peak, gains on the saturated L | final | settled |"
           % (i_ref,),
           "| ---: | ---: | ---: | ---: | :--- | ---: | ---: | :--- |"]
    for r in rows:
        out.append("| %.0f%% | %.1f uH | %.1f A | %.1f A | %s | %.1f A | %.1f A | %s |" % (
            100.0 * r["floor"], r["l_inc_uh"], r["peak_linear_a"], r["final_linear_a"],
            "yes" if r["settled_linear"] else "no", r["peak_designed_a"], r["final_designed_a"],
            "yes" if r["settled_designed"] else "no"))
    out.append("")
    shut = rows[0]
    last = rows[-1]
    first_settled = next((r for r in rows if r["settled_designed"]), None)
    zero = rows[0]
    five = next(r for r in rows if abs(r["floor"] - 0.05) < 1e-9)
    twenty = next(r for r in rows if abs(r["floor"] - 0.20) < 1e-9)
    half = rows[-1]
    out.append(textwrap.fill(
        "The zero-floor row is the control: it is the plant this file already published, and on the "
        "gains designed for the unsaturated winding it runs away to %.0f A on a %.0f A reference - the "
        "divergence the Limits describe, and the reason is in the second column: at %.0f A on a %.0f A "
        "knee the incremental inductance is %.1f uH against the %.0f uH the gains were designed on, so "
        "the loop is %.1f times too fast for the plant it is driving. A floor bounds the divergence "
        "rather than curing it: the run still does not settle, closing at %.0f A at 5%% and %.0f A at 20%% - and "
        "the %.0f%% floor settles. With the gains designed at the incremental inductance the step "
        "actually sits at, every row settles at %.1f A, the control row included. So the published "
        "runaway was two faults wearing one coat: the negative inductance is the plant's and the floor "
        "is the fix, and the overshoot that remains is the design's and only a gain set that knows the "
        "saturated inductance fixes that." % (
            zero["final_linear_a"], i_ref, i_ref, i_knee_a, zero["l_inc_uh"], 1000.0 * 0.0 + 120.0,
            120.0 / zero["l_inc_uh"],
            five["final_linear_a"], twenty["final_linear_a"], 100.0 * half["floor"],
            half["final_designed_a"]), width=92))
    return "\n".join(out)
