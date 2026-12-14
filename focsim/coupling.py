"""What the missing cross coupling would do, measured instead of asserted.

The rest of this package designs and simulates one axis, the q axis, and the README says so
under Limits. That is a real limitation, so it deserves a number rather than an adjective.

Here the plant has both axes:

    L did/dt = vd - R id + we L iq
    L diq/dt = vq - R iq - we L id - ke we

and the controller is the same q-axis PI the rest of the tool designs, with no d-axis
controller and no decoupling term. That is what happens when someone takes the single-axis
design and runs it on a real motor: the d axis is left to drift. At steady state the drift is
id = we L iq / R, which grows with speed, so at a high enough electrical frequency the d axis
carries more current than the q axis was ever asked for, and the voltage that should have
gone into torque is going into a current that produces none.

`decoupled=True` adds the usual feedforward vd = -we L iq and a d-axis PI holding id at zero,
so the same experiment can show what the term is worth. Everything is still a model: no
saturation, no iron loss, no temperature.
"""
import math

import numpy as np

from . import loops, metrics


def steady_state_d_current(motor, iq, we_rad_s):
    """The d-axis current a decoupling-free controller settles at, from the plant equations."""
    return we_rad_s * motor["L"] * iq / motor["R"]


def simulate(motor, bandwidth_hz, iq_ref=5.0, we_hz=0.0, t_end=0.004, fsw=20000.0,
             substeps=40, decoupled=False, vmax=None, bemf_feedforward=True):
    """Both axes, one q-axis PI designed by the single-axis method, optional decoupling."""
    Ts = 1.0 / fsw
    dt = Ts / substeps
    we = 2 * math.pi * we_hz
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
            if decoupled:
                err_d = 0.0 - id_c
                trial_d = integ_d + iq_pi["Ki"] * Ts * err_d
                vd = iq_pi["Kp"] * err_d + trial_d - we * L * iq_c
                integ_d = trial_d
            else:
                vd = 0.0                     # nothing holds the d axis at all
            err_q = iq_ref - iq_c
            trial_q = integ_q + Ki * Ts * err_q
            vq = Kp * err_q + trial_q + (motor["ke"] * we if bemf_feedforward else 0.0)
            vd_cmd = max(-vmax, min(vmax, vd))
            vq_cmd = max(-vmax, min(vmax, vq))
            if (vq == vq_cmd):
                integ_q = trial_q
            if decoupled and abs(vd) > vmax:
                integ_d = trial_d if abs(vd) <= vmax else integ_d
        # plant
        did = (vd_cmd - R * id_c + we * L * iq_c) / L
        diq = (vq_cmd - R * iq_c - we * L * id_c - motor["ke"] * we) / L
        id_c += did * dt
        iq_c += diq * dt
        t += dt
        if k % (substeps * 2) == 0:
            trace.append({"t": t, "id": id_c, "iq": iq_c, "vd": vd_cmd, "vq": vq_cmd})
    last = trace[-1] if trace else {"id": 0.0, "iq": 0.0}
    peak_v = max(max(abs(p["vd"]), abs(p["vq"])) for p in trace) if trace else 0.0
    return {"trace": trace, "id_final": last["id"], "iq_final": last["iq"],
            "iq_error": iq_ref - last["iq"], "we_hz": we_hz, "decoupled": decoupled,
            "peak_voltage_v": peak_v, "voltage_limited": peak_v >= vmax - 1e-9}


def max_electrical_hz(motor, iq_ref=5.0, vmax=None):
    """Electrical frequency at which the bus can just hold iq against back-EMF and coupling.

    ke*we + R*iq + we*L*iq <= vmax, solved for we. Above this the drive saturates and the
    numbers stop meaning anything, so the sweep below stays underneath it.
    """
    vmax = motor["vmax"] if vmax is None else vmax
    return (vmax - motor["R"] * iq_ref) / (motor["ke"] + motor["L"] * iq_ref) / (2 * math.pi)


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
        lines.append("| %.0f Hz | %.2f A | %.2f A | %.2f A | %.2f A | %s |" % (
            r["we_hz"], r["id_no_decoupling_a"], r["id_analytic_a"],
            r["iq_error_no_decoupling_a"], r["id_decoupled_a"],
            "limited" if r["voltage_limited"] else "ok"))
    return "\n".join(lines)
