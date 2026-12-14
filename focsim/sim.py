"""Discrete-time simulation of the two loops.

The controller runs at the PWM rate (zero-order hold). The electrical plant is
integrated with smaller steps than the control period, because with a 45 uH
winding one control period is already a few electrical time constants.

What is in the model: winding R and L, back-EMF, the voltage limit of space-vector
modulation, the current limit, PI control with optional anti-windup, inertia and
viscous friction, and a load torque step.

What is not in the model: PWM ripple, dead time, magnetic saturation, cross
coupling between the d and q axes, sensor noise and delay, temperature. The point
is to size and sanity-check gains, not to predict a real current waveform.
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


def sim_current_step(motor, bandwidth_hz, i_ref=5.0, t_end=0.004, fsw=20000.0,
                     substeps=40, anti_windup=True, wm=0.0, vmax=None, i_start=0.0,
                     delay_samples=2, noise_a=0.0, filter_hz=None, seed=0, gains=None,
                     tracking_s=None, current_limit_a=None):
    """q-axis current step. Back-EMF is held constant, so the PI has a fixed disturbance to reject.

    ``noise_a`` adds Gaussian noise of that standard deviation to the *measured* current only,
    which is what a current shunt or an observer hands the controller. ``filter_hz`` puts a
    first-order low-pass on that measurement, the usual trade: less noise, less phase margin.

    ``gains`` overrides the design: pass ``(Kp, Ki)`` to run gains that did not come from this
    motor's parameters, which is how ``focsim.autotune`` scores a loop designed from a fit.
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
    i_meas_f = i
    for _ in range(int(round(t_end / Ts))):
        i_meas = i + (rng.gauss(0.0, noise_a) if noise_a else 0.0)
        if alpha is not None:
            i_meas_f += alpha * (i_meas - i_meas_f)
            i_meas = i_meas_f
        err = i_ref - i_meas
        v_cmd, integ = _pi_step(err, integ, Kp, Ki, Ts, vmax, anti_windup,
                                tracking_s if tracking_s is not None else Kp / Ki)
        if current_limit_a is not None:
            # hold the voltage where the current stops rising; the integrator keeps its own state, so
            # the loop recovers as soon as the current is back under the limit
            if i_meas > current_limit_a:
                v_cmd = min(v_cmd, motor["R"] * current_limit_a + bemf)
            elif i_meas < -current_limit_a:
                v_cmd = max(v_cmd, motor["R"] * -current_limit_a + bemf)
        if vq:
            vq.append(v_cmd)
            v = vq.pop(0)
        else:
            v = v_cmd
        for _ in range(substeps):
            i += (v - motor["R"] * i - bemf) / motor["L"] * dt
            t += dt
        trace.append({"t": round(t, 7), "i": i, "v": v, "u": integ})
    return {"bandwidth_hz": bandwidth_hz, "Kp": Kp, "Ki": Ki, "i_ref": i_ref,
            "anti_windup": anti_windup, "fsw": fsw, "vmax": vmax,
            "delay_samples": delay_samples, "noise_a": noise_a, "filter_hz": filter_hz,
            "current_limit_a": current_limit_a,
            "trace": trace}


def sim_speed_step(motor, current_bandwidth_hz, speed_bandwidth_hz, w_ref=100.0,
                   t_end=0.30, fsw=20000.0, substeps=40, i_max=10.0,
                   load_torque_step=0.0, load_step_time=0.15, anti_windup=True, vmax=None,
                   delay_samples=2):
    """Cascade: speed PI -> iq reference -> current PI -> voltage. Speed loop runs at fsw/10."""
    Ts = 1.0 / fsw
    dt = Ts / substeps
    ci = loops.current_pi(motor, current_bandwidth_hz)
    si = loops.speed_pi(motor, speed_bandwidth_hz)
    vmax = motor["vmax"] if vmax is None else vmax
    wm = 0.0
    i = 0.0
    i_integ = 0.0
    w_integ = 0.0
    t = 0.0
    load = 0.0
    trace = []
    vq = [0.0] * max(0, int(delay_samples))
    slow = 10
    for k in range(int(round(t_end / Ts))):
        if k % slow == 0:
            err_w = w_ref - wm
            w_integ += si["Ki"] * (Ts * slow) * err_w
            iq_ref = si["Kp"] * err_w + w_integ
            if iq_ref > i_max:
                iq_ref = i_max
                if err_w > 0:
                    w_integ -= si["Ki"] * (Ts * slow) * err_w
            elif iq_ref < -i_max:
                iq_ref = -i_max
                if err_w < 0:
                    w_integ -= si["Ki"] * (Ts * slow) * err_w
        if t >= load_step_time:
            load = load_torque_step
        err_i = iq_ref - i
        v_cmd, i_integ = _pi_step(err_i, i_integ, ci["Kp"], ci["Ki"], Ts, vmax, anti_windup)
        if vq:
            vq.append(v_cmd)
            v = vq.pop(0)
        else:
            v = v_cmd
        for _ in range(substeps):
            i += (v - motor["R"] * i - motor["ke"] * wm) / motor["L"] * dt
            wm += (motor["kt"] * i - motor["B"] * wm - load) / motor["J"] * dt
            t += dt
        trace.append({"t": round(t, 7), "w": wm, "i": i, "v": v, "load": load})
    return {"current_bandwidth_hz": current_bandwidth_hz,
            "speed_bandwidth_hz": speed_bandwidth_hz,
            "w_ref": w_ref, "i_max": i_max, "load_torque_step": load_torque_step,
            "trace": trace}
