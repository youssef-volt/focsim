"""Loop design and frequency-domain margins.

The current loop sees one axis of the motor as 1 / (L*s + R). A PI controller with

    Kp = L * wc        Ki = R * wc

cancels the electrical pole and leaves a first-order closed loop with bandwidth wc.
That is the textbook design, and this module reports what it actually gives once the
voltage limit, the sampling period and the back-EMF are in the picture.

The speed loop sees the inertia as 1 / (J*s + B), driven by torque kt*iq. The same
zero-cancellation design applies:

    Kp = J * ws / kt        Ki = B * ws / kt
"""
import cmath
import math


def current_pi(motor, bandwidth_hz):
    wc = 2 * math.pi * bandwidth_hz
    return {"Kp": motor["L"] * wc, "Ki": motor["R"] * wc, "wc": wc}


def speed_pi(motor, bandwidth_hz):
    ws = 2 * math.pi * bandwidth_hz
    return {"Kp": motor["J"] * ws / motor["kt"], "Ki": motor["B"] * ws / motor["kt"], "ws": ws}


def current_loop(motor, Kp, Ki, s, delay_s=0.0, filter_hz=None):
    """Open-loop transfer function C(s) * P(s) for the q axis, back-EMF treated as a disturbance.

    delay_s models the transport delay of a real digital loop: the voltage computed in one
    control period is applied about 1.5 control periods later (PWM update plus sampling).
    """
    loop = (Kp + Ki / s) / (motor["L"] * s + motor["R"])
    if filter_hz:
        # a first-order low-pass on the current feedback, the usual answer to current-sense noise
        wf = 2 * math.pi * filter_hz
        loop = loop * wf / (s + wf)
    if delay_s:
        return loop * cmath.exp(-s * delay_s)
    return loop


def speed_loop(motor, Kp, Ki, s, current_bandwidth_hz, delay_s=0.0):
    """Open loop for the speed controller: PI * (current loop as a first-order lag) * inertia."""
    wc = 2 * math.pi * current_bandwidth_hz
    lag = wc / (s + wc)
    loop = (Kp + Ki / s) * lag * motor["kt"] / (motor["J"] * s + motor["B"])
    if delay_s:
        return loop * cmath.exp(-s * delay_s)
    return loop


def current_loop_z(motor, Kp, Ki, fsw, delay_samples=1):
    """The same current loop as the digital one that actually runs, as a function of s = jw.

    The continuous ``current_loop`` has no sampling in it, so its margins are the margins of a loop
    nobody builds. This discretises the plant exactly for a zero-order hold - ``G(z) = (1/R)(1-a)/(z-a)``
    with ``a = exp(-T R/L)`` - puts the PI in velocity form with ``delay_samples`` of transport delay,
    and evaluates the open loop at ``z = exp(s T)``. The result plugs into ``margins`` unchanged, so the
    two answers are read by the same code.
    """
    T = 1.0 / fsw
    a = math.exp(-T * motor["R"] / motor["L"])
    g_plant = (1.0 - a) / motor["R"]

    def tf(s):
        z = cmath.exp(s * T)
        plant = g_plant / (z - a)
        pi = Kp + Ki * T * z / (z - 1.0)
        return pi * plant / (z ** delay_samples)

    return tf


#: switching frequencies a design might be clocked at, Hz
FSW_ROWS = (1000.0, 2000.0, 20000.0)


def sampled_margins(motor, bandwidth_hz, fsw_rows=FSW_ROWS, delay_samples=1):
    """Continuous margin beside the margin of the same design clocked at each switching frequency."""
    g = current_pi(motor, bandwidth_hz)
    cont = margins(lambda s: current_loop(motor, g["Kp"], g["Ki"], s))
    rows = []
    for fsw in fsw_rows:
        m = margins(current_loop_z(motor, g["Kp"], g["Ki"], fsw, delay_samples),
                    f_max=0.49 * fsw)
        rows.append({"fsw_hz": fsw, "phase_margin_deg": m["phase_margin_deg"],
                     "crossover_hz": m["crossover_hz"], "ratio": fsw / bandwidth_hz,
                     "stable": m["phase_margin_deg"] is not None
                     and m["phase_margin_deg"] > 0.0})
    return {"design_hz": bandwidth_hz, "continuous_pm_deg": cont["phase_margin_deg"],
            "continuous_crossover_hz": cont["crossover_hz"], "rows": rows}


def sampled_markdown(rep):
    out = ["| design | sampling | sampling ratio | sampled phase margin | crossover |",
           "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        pm = "%.1f deg" % r["phase_margin_deg"] if r["phase_margin_deg"] is not None else "none"
        xo = "%.0f Hz" % r["crossover_hz"] if r["crossover_hz"] is not None else "-"
        out.append("| %.0f Hz (continuous %.0f deg) | %.0f Hz | %.0fx | %s | %s |" % (
            rep["design_hz"], rep["continuous_pm_deg"], r["fsw_hz"], r["ratio"], pm, xo))
    return "\n".join(out)


def margins(tf, f_min=1.0, f_max=200000.0, points=4000):
    """Phase margin, gain margin and crossover frequency from a numeric sweep of the open loop.

    Returns None for a margin that does not exist in the swept range, which is itself
    the answer for an unstable design.
    """
    freqs = [f_min * (f_max / f_min) ** (i / (points - 1)) for i in range(points)]
    prev = None
    gain_cross = None
    phase_cross = None
    phase_shift = 0.0
    last_phase = None
    for f in freqs:
        s = 2j * math.pi * f
        g = tf(s)
        mag_db = 20 * math.log10(abs(g)) if abs(g) > 0 else -400.0
        raw = math.degrees(cmath.phase(g))
        # unwrap: cmath.phase jumps by 360 degrees at the branch cut
        if last_phase is not None:
            if raw - last_phase < -180.0:
                phase_shift += 360.0
            elif raw - last_phase > 180.0:
                phase_shift -= 360.0
        last_phase = raw
        phase = raw + phase_shift
        if prev is not None:
            f0, m0, p0 = prev
            if gain_cross is None and m0 > 0 >= mag_db:
                # linear interpolation in log frequency
                t = m0 / (m0 - mag_db) if m0 != mag_db else 0.0
                fg = f0 * (f / f0) ** t
                pg = p0 + (phase - p0) * t
                gain_cross = (fg, pg + 180.0)
            if phase_cross is None and p0 > -180.0 >= phase:
                t = (p0 + 180.0) / (p0 - phase) if p0 != phase else 0.0
                fg = f0 * (f / f0) ** t
                mg = m0 + (mag_db - m0) * t
                phase_cross = (fg, -mg)
        prev = (f, mag_db, phase)
    out = {
        "phase_at_1hz_deg": None,
        "crossover_hz": gain_cross[0] if gain_cross else None,
        "phase_margin_deg": gain_cross[1] if gain_cross else None,
        "gain_margin_db": phase_cross[1] if phase_cross else None,
        "gain_margin_hz": phase_cross[0] if phase_cross else None,
    }
    return out


def closed_loop_bandwidth(tf, f_min=0.5, f_max=100000.0, points=6000, drop_db=-3.0):
    """-3 dB point of |L/(1+L)|, found on a log frequency grid."""
    best = None
    for i in range(points):
        f = f_min * (f_max / f_min) ** (i / (points - 1))
        s = 2j * math.pi * f
        L = tf(s)
        cl = L / (1 + L)
        mag = 20 * math.log10(abs(cl)) if abs(cl) > 0 else -400.0
        if mag >= drop_db:
            best = f
        else:
            break
    return best
