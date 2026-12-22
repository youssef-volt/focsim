"""What the bridge costs: conduction, switching, and where one overtakes the other.

The Limits have said since the first version that switching loss, gate drive, reverse recovery and the
switches' capacitance are absent. Everything else in this package prices the motor and the loop; none
of it says what fraction of the power the inverter eats, or which loss dominates at the switching
frequency a design chooses. That is a decision the tool could not support, and this module is the
arithmetic for it.

Two losses, both closed form, both with the model stated:

* **Conduction.** One device carries a phase current at any instant, so a phase loses
  ``rds_on * i^2`` and three phases lose ``3 * rds_on * i_rms^2``. That is exact for an ideal
  modulation with no dead time; the dead interval moves it by the fraction of the period the diode
  carries instead, which is ``dead_time_s * fsw`` per edge and is counted separately below.
* **Switching.** Each of the six devices makes one transition per switching period, and the energy of
  a transition is taken to scale with the voltage it commutates and the current it carries:
  ``E = E_ref * (vdc / v_ref) * (|i| / i_ref)``. A sinusoidal current spends its time at
  ``(2/pi) * i_peak`` on average, so the bridge loses
  ``6 * fsw * k * vdc * (2/pi) * i_peak`` with ``k = E_ref / (v_ref * i_ref)`` in seconds.

The conduction term now includes the switching ripple, which it did not. The current inside a period
is a triangle about the fundamental, and the loss goes as the square of the *total* rms, so a phase
loses ``rds * (i_rms^2 + var(delta))`` where ``var`` is the cycle-averaged variance of the ripple.
At a fixed duty that variance is ``delta^2 / 12`` with ``delta = vdc d (1 - d) / (L fsw)``; the duty
moves over the fundamental, so it is integrated over the cycle. On the 5065 at 48 V and 20 kHz the
ripple is 5 A peak to peak against a 7.07 A peak fundamental, so this is not a correction to ignore -
and because the ripple is set by the bus and the inductance rather than by the load, it matters more
the lighter the drive is run.

Neither has a temperature in it, the switching term still uses the current the motor draws rather than
the ripple peaks it charges at, and the reference energy is an assumed device rather than a measured
one. Those are the limits, stated where they belong.

The number worth having is the crossing: below it the bridge loses conduction, above it switching, and
the frequency where they meet is what a switching-frequency choice is actually trading against.
"""
import math
import textwrap

from . import motor as motor_mod

#: an assumed device: 20 mOhm on-resistance, and 60 uJ of turn-on plus turn-off at 400 V and 10 A
RDS_ON_OHM: float = 0.020
E_SW_REF_J: float = 60.0e-6
V_REF_V: float = 400.0
I_REF_A: float = 10.0


#: points in the integral over one fundamental period that the ripple variance needs
RIPPLE_STEPS: int = 512

#: how the device moves with junction temperature, per kelvin from 25 C. Typical silicon values -
#: a MOSFET's on-resistance rises about 0.4%/K and a silicon diode's forward drop falls about 2 mV/K
#: - and they belong to the same assumed device as the on-resistance and the reference energy, not
#: to a part number.
RDS_TEMPCO_PER_K: float = 0.004
VF_TEMPCO_V_PER_K: float = -0.002
T_REF_C: float = 25.0


def rds_at(rds_on_ohm: float, t_junction_c: float = T_REF_C) -> float:
    """On-resistance at a junction temperature, Ohm."""
    return rds_on_ohm * (1.0 + RDS_TEMPCO_PER_K * (t_junction_c - T_REF_C))


def vf_at(vf_v: float, t_junction_c: float = T_REF_C) -> float:
    """Diode forward drop at a junction temperature, V, floored where the linear fit stops meaning."""
    return max(vf_v + VF_TEMPCO_V_PER_K * (t_junction_c - T_REF_C), 0.2)


def conduction_loss(i_rms: float, rds_on_ohm: float = RDS_ON_OHM, phases: int = 3,
                    ripple_var_a2: float = 0.0) -> float:
    """Bridge conduction loss, W: one device per phase at any instant, so ``3 rds i_rms^2``.

    ``ripple_var_a2`` is the cycle-averaged variance of the switching ripple, in A^2. The current
    squared is the fundamental's mean square plus the ripple's variance, so a ripple the size of the
    load adds a third of it again to the loss.
    """
    return phases * rds_on_ohm * (i_rms * i_rms + ripple_var_a2)


def ripple_variance_a2(motor, i_rms: float, fsw_hz: float, modulation: float = 0.85,
                       steps: int = RIPPLE_STEPS) -> float:
    """Cycle-averaged variance of the switching ripple in one phase, A^2.

    The current inside a period is a triangle whose peak-to-peak is ``vdc d (1 - d) / (L fsw)``,
    where ``d`` is that phase's duty at that instant. A triangle's variance about its own mean is
    ``delta^2 / 12``, and the duty sweeps across the fundamental as ``0.5 + e(theta) / vdc``, so the
    variance the loss integral wants is the average of ``delta^2 / 12`` over one electrical period.
    At zero back-EMF the duty is 0.5 everywhere and this reduces to ``(vdc / (4 L fsw))^2 / 12``.
    """
    i_peak = i_rms * math.sqrt(2.0)
    v_phase_peak = modulation * motor["vmax"]
    inside = v_phase_peak ** 2 - (i_peak * motor["R"]) ** 2
    e_phase_peak = math.sqrt(max(inside, 0.0))
    vdc = motor["vdc_v"]
    total = 0.0
    for k in range(steps):
        theta = 2.0 * math.pi * (k + 0.5) / steps
        duty = 0.5 + e_phase_peak * math.sin(theta) / vdc
        delta = vdc * duty * (1.0 - duty) / (motor["L"] * fsw_hz)
        total += delta * delta / 12.0
    return total / steps


def switching_energy(vdc_v: float, i_a: float, e_ref_j: float = E_SW_REF_J,
                     v_ref_v: float = V_REF_V, i_ref_a: float = I_REF_A) -> float:
    """Energy of one commutation, J, scaled from the reference device by volts and amps."""
    return e_ref_j * (abs(vdc_v) / v_ref_v) * (abs(i_a) / i_ref_a)


#: how fast the switching energy itself rises with junction temperature, per K. Zero is what this
#: package shipped with; a real device's tail current and gate charge both grow with temperature, and
#: the coefficient is a property of the die nobody here has a datasheet for, which is why it is swept.
E_SW_TEMPCO_PER_K: float = 0.0


def switching_current_average(motor, i_rms: float, fsw_hz: float, modulation: float = 0.85,
                              steps: int = RIPPLE_STEPS) -> float:
    """The current a commutation actually carries, averaged over the fundamental, ripple included.

    The switching term has always been priced at ``(2/pi) i_peak``, the mean absolute value of the
    fundamental, and the Limits say so: "the switching term still uses the current the motor draws
    rather than the ripple peaks it charges at". A device turns off carrying ``i + delta/2`` and turns
    on carrying ``i - delta/2``, where ``delta`` is the period's own peak-to-peak ripple, so the pair
    averages to ``|i|`` only when the ripple is small against the current. At light load it is not:
    the same ripple that keeps the conduction loss alive keeps the switching loss alive, and the
    average is floored at ``delta/2`` rather than falling to zero.
    """
    i_peak = i_rms * math.sqrt(2.0)
    vdc = motor["vdc_v"]
    inside = (modulation * motor["vmax"]) ** 2 - (i_peak * motor["R"]) ** 2
    e_phase_peak = math.sqrt(max(inside, 0.0))
    total = 0.0
    for k in range(steps):
        theta = 2.0 * math.pi * (k + 0.5) / steps
        duty = 0.5 + e_phase_peak * math.sin(theta) / vdc
        delta = vdc * duty * (1.0 - duty) / (motor["L"] * fsw_hz)
        i = i_peak * math.sin(theta)
        total += 0.5 * (abs(i + 0.5 * delta) + abs(i - 0.5 * delta))
    return total / steps


def switching_loss(fsw_hz: float, vdc_v: float, i_peak_a: float, e_ref_j: float = E_SW_REF_J,
                   v_ref_v: float = V_REF_V, i_ref_a: float = I_REF_A, devices: int = 6,
                   t_junction_c: float = T_REF_C, e_tempco_per_k: float = E_SW_TEMPCO_PER_K,
                   i_avg_a: float | None = None) -> float:
    """Bridge switching loss for a sinusoidal current, W.

    ``devices`` transitions per period - six for a three-phase bridge - and the current averaged over
    a period as ``(2/pi) i_peak``, which is what a sine spends its time at.
    """
    i_avg = ((2.0 / math.pi) * abs(i_peak_a) if i_avg_a is None else abs(i_avg_a))
    e_ref = e_ref_j * (1.0 + e_tempco_per_k * (t_junction_c - T_REF_C))
    return devices * fsw_hz * switching_energy(vdc_v, i_avg, e_ref, v_ref_v, i_ref_a)


#: the gate side of the same assumed device: the charge it takes to switch, the charge that has to
#: move while the drain is swinging (the Miller charge), the drive voltage and the plateau it sits at.
#: The gate resistor that reproduces ``E_SW_REF_J`` is 10 ohm, which is what the calibration below
#: checks: 15 nC through 10 ohm with 5 V across the resistor is a 30 ns edge, and half of 400 V times
#: 10 A times 30 ns is the 60 uJ the rest of this module is built on.
QG_C: float = 20.0e-9
QGD_C: float = 15.0e-9
VGS_V: float = 10.0
V_PLATEAU_V: float = 5.0
RG_REF_OHM: float = 10.0


def gate_charge_loss(fsw_hz: float, devices: int = 6, qg_c: float = QG_C,
                     vgs_v: float = VGS_V) -> float:
    """What the gate drive itself dissipates, W: ``devices * Qg * Vgs * f``.

    Every transition moves ``Qg`` of charge from the driver to the gate and back, so the driver's
    supply delivers ``Qg Vgs`` per device per period and all of it ends as heat in the gate resistor.
    It does not depend on the current, the duty or the bus - the gate is charged whether or not the
    device is carrying anything - which makes it the same kind of term as the output capacitance.
    """
    return devices * qg_c * vgs_v * fsw_hz


def edge_time_s(rg_ohm: float = RG_REF_OHM, qgd_c: float = QGD_C, vgs_v: float = VGS_V,
                v_plateau_v: float = V_PLATEAU_V) -> float:
    """How long the drain takes to swing, s: ``Qgd Rg / (Vgs - Vplateau)``.

    While the drain is moving, the gate sits on the Miller plateau and the driver's current is
    ``(Vgs - Vplateau) / Rg``, so the charge that has to move takes ``Qgd`` over that current. This is
    the edge time the switching loss is really a function of, and it is a resistor and a charge -
    neither of which the loss model has ever asked for.
    """
    if vgs_v <= v_plateau_v:
        raise ValueError("the drive has to sit above the plateau to move any charge")
    return qgd_c * rg_ohm / (vgs_v - v_plateau_v)


def switching_energy_from_edge(vdc_v: float, i_a: float, t_edge_s: float) -> float:
    """Energy of one commutation from the overlap alone, J: ``vdc * i * t / 2``.

    The voltage and the current cross over the edge as a triangle, so the product integrates to half
    the rectangle. It is the same quantity ``switching_energy`` scales from a reference device, which
    is what lets the gate drive be checked against the number this module already published.
    """
    return 0.5 * abs(vdc_v) * abs(i_a) * t_edge_s


def diode_loss(i_rms: float, fsw_hz: float, dead_time_s: float, vf_v: float = 0.7) -> float:
    """What the dead interval costs in diode drop, W.

    During each dead interval the current freewheels through a diode at its forward drop, and the two
    edges of a period carry it for ``2 * t_dead``: so a phase loses ``vf * i * 2 t_dead fsw`` on
    average, with the current taken at its mean absolute value.
    """
    i_avg = (2.0 / math.sqrt(2.0)) * abs(i_rms)
    return 3.0 * vf_v * i_avg * 2.0 * dead_time_s * fsw_hz


def drive(motor, i_rms: float, fsw_hz: float = 20000.0, dead_time_s: float = 0.0,
          rds_on_ohm: float = RDS_ON_OHM, e_ref_j: float = E_SW_REF_J,
          vf_v: float = 0.7, modulation: float = 0.85, ripple: bool = True,
          t_junction_c: float = T_REF_C, e_tempco_per_k: float = E_SW_TEMPCO_PER_K,
          q_rr_ref_c: float = 0.0) -> dict:
    """Every loss at one operating point, and the efficiency that comes out of them.

    ``i_rms`` is the phase current the motor draws, so the copper loss in the winding and the
    conduction loss in the bridge come from the same number. The speed is the one at which this
    current needs ``modulation`` of the linear range, with the impedance drop taken as resistive:
    ``Ê = sqrt((m vmax)^2 - (R Î)^2)`` and ``wm = Ê / ke``. The reactive drop ``we L Î`` is left out,
    which is a stated limit rather than an oversight: at these pole counts and speeds it is the
    smaller of the two, and it would make the operating point a root find rather than a line.

    The mechanical output is ``3 E_rms i_rms`` with ``E_rms = ke wm / sqrt(2)``, the current in phase
    with the back-EMF - a surface-mount machine at ``id = 0``, which is what every loop in this
    package drives.
    """
    i_peak = i_rms * math.sqrt(2.0)
    vdc = motor["vdc_v"]
    v_phase_peak = modulation * motor["vmax"]
    inside = v_phase_peak ** 2 - (i_peak * motor["R"]) ** 2
    e_phase_peak = math.sqrt(max(inside, 0.0))
    wm = e_phase_peak / motor["ke"]
    p_out = 3.0 * (motor["ke"] * wm / math.sqrt(2.0)) * i_rms
    p_cu = 3.0 * i_rms * i_rms * motor["R"]
    ripple_var = (ripple_variance_a2(motor, i_rms, fsw_hz, modulation) if ripple else 0.0)
    # the device's own temperature: the bridge is at its junction temperature, so the resistance it
    # conducts through and the drop the diode carries are the values at that temperature, not at 25 C
    rds_hot = rds_at(rds_on_ohm, t_junction_c)
    vf_hot = vf_at(vf_v, t_junction_c)
    p_cond = conduction_loss(i_rms, rds_hot, ripple_var_a2=ripple_var)
    p_cond_dc = conduction_loss(i_rms, rds_hot)
    p_sw = switching_loss(fsw_hz, vdc, i_peak, e_ref_j, t_junction_c=t_junction_c,
                          e_tempco_per_k=e_tempco_per_k)
    p_diode = diode_loss(i_rms, fsw_hz, dead_time_s, vf_hot)
    # zero by default: the body diode's stored charge is a device parameter nobody here measured, so
    # every table in this package is the no-recovery case unless it is asked for. `rr_sweep` is what
    # it is worth when it is.
    p_recovery = (reverse_recovery_loss(i_rms, fsw_hz, dead_time_s, vdc, q_rr_ref_c)
                  if q_rr_ref_c else 0.0)
    p_inv = p_cond + p_sw + p_diode + p_recovery
    p_in = p_out + p_cu + p_inv
    return {"i_rms": i_rms, "i_peak_a": i_peak, "fsw_hz": fsw_hz, "dead_time_s": dead_time_s,
            "rds_on_ohm": rds_hot, "rds_on_cold_ohm": rds_on_ohm, "vf_v": vf_hot,
            "t_junction_c": t_junction_c, "modulation": modulation,
            "wm_rad_s": wm, "rpm": wm * 60.0 / (2.0 * math.pi),
            "p_out_w": p_out, "p_copper_w": p_cu, "p_conduction_w": p_cond,
            "p_conduction_mean_w": p_cond_dc, "ripple_var_a2": ripple_var,
            "ripple_share_pct": (100.0 * (p_cond - p_cond_dc) / p_cond_dc) if p_cond_dc else None,
            "p_switching_w": p_sw, "p_diode_w": p_diode, "p_recovery_w": p_recovery,
            "p_inverter_w": p_inv,
            "p_in_w": p_in, "efficiency": p_out / p_in if p_in else None,
            "inverter_share_pct": 100.0 * p_inv / p_in if p_in else None,
            "conduction_share_pct": 100.0 * p_cond / p_inv if p_inv else None,
            "p_inverter_mean_w": p_cond_dc + p_sw + p_diode}


#: reverse-recovery charge of one body diode at the reference current, C. An assumed device, like the
#: on-resistance and the reference energy: 100 nC at 10 A is a plausible 30 V-class MOSFET body diode,
#: and it is a parameter here rather than a number from a datasheet, because there is no datasheet.
Q_RR_REF_C: float = 100.0e-9

#: how long the diode has to carry current before its stored charge is all there, s. Reverse recovery
#: is charge stored in the drift region while the junction is forward biased, and it saturates within
#: a few hundred nanoseconds of conduction - which is why the dead interval, not the load, is what
#: decides how much of it there is to remove.
RR_FILL_S: float = 100.0e-9


def reverse_recovery_loss(i_rms: float, fsw_hz: float, dead_time_s: float, vdc_v: float,
                          q_rr_ref_c: float = Q_RR_REF_C, i_ref_a: float = I_REF_A,
                          fill_s: float = RR_FILL_S) -> float:
    """What the body diode's stored charge costs, W, and why dead time is what creates it.

    When the high-side device turns on it has to remove the charge the low-side body diode stored
    while it was conducting, and that charge comes out at the bus voltage: ``Q_rr * vdc`` per event,
    once per phase per period. The charge is proportional to the current the diode was carrying and
    saturates with how long it carried it, ``Q_rr = q_ref (i / i_ref) (1 - exp(-t_cond / fill_s))``.

    The coupling is the point. In a synchronous bridge the body diode only conducts during the dead
    interval, so ``t_cond = 2 t_dead``: with no dead time there is no diode conduction and no
    recovery at all, and a microsecond is already long enough to store the whole charge. So dead time
    costs twice - the drop it puts in series, which `diode_loss` prices, and the charge it leaves
    behind, which this does - and the second is the larger of the two at any real bus voltage.

    The current is taken at its mean absolute value over the fundamental, ``(2/pi) i_peak``, the same
    average the switching term uses, because the recovery happens at whichever current the phase is
    carrying when the edge arrives.
    """
    if fsw_hz <= 0.0:
        raise ValueError("the switching frequency must be positive")
    i_avg = (2.0 / math.pi) * math.sqrt(2.0) * abs(i_rms)
    t_cond = 2.0 * max(dead_time_s, 0.0)
    fill = 1.0 - math.exp(-t_cond / fill_s) if fill_s > 0.0 else 1.0
    q_rr = q_rr_ref_c * (i_avg / i_ref_a) * fill
    return 3.0 * fsw_hz * q_rr * abs(vdc_v)


#: the switches' output capacitance to price, farad. 1 nF is a small MOSFET's at a low bus voltage
#: and 5 nF a big die's; assumed, like every other device parameter in this module.
COSS_F = 1.0e-9
COSS_SWEEP_F = (0.5e-9, 1.0e-9, 2.0e-9, 5.0e-9)


def coss_loss(fsw_hz: float, vdc_v: float, c_oss_f: float = COSS_F, devices: int = 6) -> float:
    """What the switches' own output capacitance costs, W, with no regard for the load at all.

    Every device's ``C_oss`` is charged to the bus and discharged once per period, and the energy in
    it, ``0.5 C vdc^2``, is dissipated in the channel of whichever device turns on. Six devices in a
    three-phase bridge, so ``3 C vdc^2 f``. There is no current in the expression, which is the whole
    point: it is the loss the bridge pays with the motor stopped, and the reason a drive's efficiency
    peaks at some current and falls on both sides of it.
    """
    if fsw_hz < 0.0 or vdc_v < 0.0 or c_oss_f < 0.0:
        raise ValueError("frequency, voltage and capacitance are not negative")
    return 0.5 * devices * c_oss_f * vdc_v * vdc_v * fsw_hz


def coss_sweep(motor, currents=(0.2, 1.0, 5.0), fsw_list=(20000.0, 40000.0, 100000.0),
               coss_list=COSS_SWEEP_F, dead_time_s: float = 0.5e-6) -> list[dict]:
    """The capacitance term beside the bridge loss it is part of, load by load."""
    rows = []
    for i_rms in currents:
        for f in fsw_list:
            base = drive(motor, i_rms, f, dead_time_s)
            for c in coss_list:
                p = coss_loss(f, motor["vdc_v"], c)
                rows.append({"i_rms": i_rms, "fsw_hz": f, "c_oss_f": c, "p_coss_w": p,
                             "p_bridge_w": base["p_inverter_w"] + p,
                             "share_pct": 100.0 * p / (base["p_inverter_w"] + p)})
    return rows


def coss_markdown(rows: list[dict]) -> str:
    lines = ["| Current (A rms) | Switching (kHz) | C_oss (nF) | Coss loss (W) | Bridge with it (W)"
             " | Share |",
             "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.1f | %.0f | %.1f | %.3f | %.2f | %.1f%% |" % (
            r["i_rms"], r["fsw_hz"] / 1e3, r["c_oss_f"] * 1e9, r["p_coss_w"],
            r["p_bridge_w"], r["share_pct"]))
    light = [r for r in rows if r["i_rms"] == rows[0]["i_rms"] and r["fsw_hz"] == 20000.0]
    heavy = [r for r in rows if r["i_rms"] == rows[-1]["i_rms"] and r["fsw_hz"] == 20000.0]
    fast = [r for r in rows if r["fsw_hz"] == 100000.0 and r["c_oss_f"] == 1.0e-9]
    lines.append("")
    lines.append(textwrap.fill(
        "At 1 nF and 20 kHz the capacitance is worth %.3f W whatever the motor is doing: %.1f%% of the "
        "bridge at %.1f A rms and %.1f%% of it at %.1f A, which is the shape of a term with no current "
        "in it. At 100 kHz the same nanofarad is %.2f W and %.1f%% of the bridge at %.1f A. So this is "
        "the floor under the drive's efficiency, not a correction to the conduction loss: it is the "
        "reason the light-load numbers in the table above cannot be improved by any control. At 20 kHz "
        "and 5 A it is 5.8%% of the bridge, which is why the default tables can leave it out; at "
        "20 kHz and 0.2 A it is 64%%, which is why the idle verdict has to name it. The capacitance is an assumed "
        "nanofarad; what the table gives is the shape and the ratio, not a device's number." % (
            light[1]["p_coss_w"], light[1]["share_pct"], light[1]["i_rms"],
            heavy[1]["share_pct"], heavy[1]["i_rms"], fast[0]["p_coss_w"], fast[0]["share_pct"],
            fast[0]["i_rms"]), width=92))
    return "\n".join(lines)


def rr_sweep(motor, i_rms: float = 5.0, fsw_list=(10000.0, 20000.0, 40000.0),
             dead_times=(0.0, 0.25e-6, 0.5e-6, 1.0e-6, 2.0e-6),
             rds_on_ohm: float = RDS_ON_OHM, e_ref_j: float = E_SW_REF_J) -> list[dict]:
    """Reverse recovery against dead time and frequency, beside the bridge loss without it."""
    rows = []
    for f in fsw_list:
        for t_d in dead_times:
            base = drive(motor, i_rms, f, t_d, rds_on_ohm, e_ref_j)
            p_rr = reverse_recovery_loss(i_rms, f, t_d, motor["vdc_v"])
            rows.append({"fsw_hz": f, "dead_time_s": t_d, "p_recovery_w": p_rr,
                         "p_bridge_w": base["p_inverter_w"],
                         "p_bridge_with_w": base["p_inverter_w"] + p_rr,
                         "recovery_share_pct": 100.0 * p_rr / (base["p_inverter_w"] + p_rr),
                         "p_diode_w": base["p_diode_w"],
                         "efficiency_with": base["p_out_w"] / (base["p_in_w"] + p_rr)})
    return rows


def rr_markdown(rows: list[dict]) -> str:
    lines = ["| Switching (kHz) | Dead time (us) | Diode drop (W) | Recovery (W) | Bridge (W)"
             " | Recovery share |",
             "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.0f | %.2f | %.2f | %.2f | %.2f | %.1f%% |" % (
            r["fsw_hz"] / 1e3, r["dead_time_s"] * 1e6, r["p_diode_w"], r["p_recovery_w"],
            r["p_bridge_with_w"], r["recovery_share_pct"]))
    zero = next(r for r in rows if r["dead_time_s"] == 0.0)
    half = next(r for r in rows if abs(r["dead_time_s"] - 0.5e-6) < 1e-12)
    one = next(r for r in rows if abs(r["dead_time_s"] - 1.0e-6) < 1e-12)
    two = next(r for r in rows if abs(r["dead_time_s"] - 2.0e-6) < 1e-12)
    lines.append("")
    lines.append(textwrap.fill(
        "At 20 kHz the dead interval's own drop costs %.2f W at 0.5 us and %.2f W at 1 us, and the "
        "charge it leaves in the diode costs %.2f W at either. So the recovery is not the larger of "
        "the two - it is %.0f%% of the drop at 1 us - and the reason is the shape rather than the "
        "size: the charge is fully stored within half a microsecond, so extra dead time buys no more "
        "of it (%.2f W at 2 us against %.2f W at 0.5), while the drop goes on being paid for every "
        "microsecond of dead time there is (%.2f W against %.2f W). What the charge is worth is its "
        "share of the bridge: %.1f%% at 20 kHz and %.1f%% at 40 kHz. At zero dead time it is nothing "
        "at all, and that is the coupling this model was missing - in a synchronous bridge the body "
        "diode only conducts while both devices are off, so the recovery is a cost of the dead time "
        "and not of the load. The charge is assumed (100 nC at 10 A) and scales linearly with it, so "
        "this column is a shape and a ratio, not a device's number."
        % (half["p_diode_w"], one["p_diode_w"], one["p_recovery_w"],
           100.0 * one["p_recovery_w"] / one["p_diode_w"] if one["p_diode_w"] else 0.0,
           two["p_recovery_w"], half["p_recovery_w"], two["p_diode_w"], half["p_diode_w"],
           next(r["recovery_share_pct"] for r in rows
                if abs(r["fsw_hz"] - 20000.0) < 1.0 and abs(r["dead_time_s"] - 0.5e-6) < 1e-12),
           next(r["recovery_share_pct"] for r in rows
                if abs(r["fsw_hz"] - 40000.0) < 1.0 and abs(r["dead_time_s"] - 0.5e-6) < 1e-12)),
        width=92))
    return "\n".join(lines)


#: the frequency the ripple variance is computed at; it scales as 1/fsw^2 from there
RIPPLE_REF_HZ: float = 20000.0


def crossover_fsw(motor, i_rms: float, rds_on_ohm: float = RDS_ON_OHM,
                  e_ref_j: float = E_SW_REF_J, ripple: bool = True,
                  t_junction_c: float = T_REF_C, switching_ripple: bool = False) -> float:
    """The switching frequency at which switching loss equals conduction loss, Hz.

    ``3 rds (i_rms^2 + var) = 6 fsw k vdc (2/pi) i_peak`` solved for ``fsw``: below it the bridge is
    paying for resistance, above it for transitions. With the ripple in, this is a root rather than a
    division, because the ripple variance falls as ``1/fsw^2``: the conduction loss chases the
    switching loss from below as the frequency rises, and a light load crosses at a frequency where
    its own ripple is what the bridge is paying for.
    """
    k = e_ref_j / (V_REF_V * I_REF_A)
    i_peak = i_rms * math.sqrt(2.0)
    rds_hot = rds_at(rds_on_ohm, t_junction_c)
    var_ref = ripple_variance_a2(motor, i_rms, RIPPLE_REF_HZ) if ripple else 0.0

    def gap(f: float) -> float:
        cond = conduction_loss(i_rms, rds_hot,
                              ripple_var_a2=var_ref * (RIPPLE_REF_HZ / f) ** 2)
        i_avg = ((2.0 / math.pi) * i_peak if not switching_ripple
                 else switching_current_average(motor, i_rms, f))
        return cond - 6.0 * f * k * motor["vdc_v"] * i_avg

    lo, hi = 1.0e2, 1.0e7
    if gap(lo) <= 0.0:
        return lo
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if gap(mid) > 0.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def fsw_sweep(motor, i_rms: float = 5.0, fsw_list=(5000.0, 10000.0, 20000.0, 40000.0, 80000.0),
              dead_time_s: float = 0.5e-6, rds_on_ohm: float = RDS_ON_OHM,
              e_ref_j: float = E_SW_REF_J) -> list[dict]:
    """Every switching frequency in the list, with the losses and the efficiency at each."""
    return [drive(motor, i_rms, f, dead_time_s, rds_on_ohm, e_ref_j) for f in fsw_list]


def to_markdown(rows: list[dict]) -> str:
    lines = ["| Switching (kHz) | Conduction (W) | Switching (W) | Diode (W) | Bridge (W)"
             " | Copper (W) | Efficiency |",
             "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.0f | %.2f | %.2f | %.3f | %.2f | %.2f | %.1f%% |"
                     % (r["fsw_hz"] / 1000.0, r["p_conduction_w"], r["p_switching_w"],
                        r["p_diode_w"], r["p_inverter_w"], r["p_copper_w"],
                        100.0 * r["efficiency"]))
    return "\n".join(lines)


def crossover_sweep(motor, currents=(0.5, 1.0, 2.0, 5.0, 10.0),
                    rds_on_ohm: float = RDS_ON_OHM, e_ref_j: float = E_SW_REF_J) -> list[dict]:
    """The crossing against current: conduction goes as i^2 and switching as i, so light load switches."""
    rows = []
    for i in currents:
        f = crossover_fsw(motor, i, rds_on_ohm, e_ref_j)
        at20 = drive(motor, i, 20000.0, 0.5e-6, rds_on_ohm, e_ref_j)
        rows.append({"i_rms": i, "crossover_hz": f,
                     "crossover_mean_only_hz": crossover_fsw(motor, i, rds_on_ohm, e_ref_j,
                                                             ripple=False),
                     "conduction_at_20k_w": at20["p_conduction_w"],
                     "switching_at_20k_w": at20["p_switching_w"],
                     "switching_dominates": at20["p_switching_w"] > at20["p_conduction_w"]})
    return rows


def crossover_markdown(rows: list[dict]) -> str:
    lines = ["| Current (A rms) | Conduction at 20 kHz (W) | Switching at 20 kHz (W) | Crossover (kHz)"
             " | Which dominates at 20 kHz |",
             "| ---: | ---: | ---: | ---: | :--- |"]
    for r in rows:
        lines.append("| %.1f | %.3f | %.3f | %.0f | %s |"
                     % (r["i_rms"], r["conduction_at_20k_w"], r["switching_at_20k_w"],
                        r["crossover_hz"] / 1000.0,
                        "switching" if r["switching_dominates"] else "conduction"))
    return "\n".join(lines)


#: bridge thermal resistances the closed loop is priced at, K/W junction to ambient. Assumed: this
#: package has no package thermal model, so the resistance is a number you supply, like the motor's.
BRIDGE_RTHS = (1.0, 2.0, 5.0, 10.0)


def bridge_thermal(motor, i_rms: float = 5.0, fsw_hz: float = 20000.0,
                   dead_time_s: float = 0.5e-6, rths=BRIDGE_RTHS,
                   ambient_c: float = 25.0, e_tempco_per_k: float = E_SW_TEMPCO_PER_K,
                   **kw) -> list[dict]:
    """Where the bridge's own junction temperature settles, and what the loss becomes there.

    The Limits said the junction temperature was an input rather than a solution: the loss depends on
    it and nothing said what it was. It is a fixed point of ``T = ambient + Rth P(T)``, which
    converges in a handful of passes because ``P`` rises only 0.4%/K through the on-resistance. What
    the fixed point says is worth knowing before quoting a hot number: at 5 A rms on the 5065 the
    bridge settles at 49 C even with a poor 10 K/W path, so the 125 C column is a bound you set, not
    a temperature this drive reaches on its own.
    """
    rows = []
    cold = drive(motor, i_rms, fsw_hz, dead_time_s, t_junction_c=ambient_c, **kw)
    for rth in rths:
        t = ambient_c
        for _ in range(80):
            p = drive(motor, i_rms, fsw_hz, dead_time_s, t_junction_c=t,
                      e_tempco_per_k=e_tempco_per_k, **kw)["p_inverter_w"]
            nxt = ambient_c + rth * p
            if abs(nxt - t) < 1e-9:
                t = nxt
                break
            t = nxt
        p = drive(motor, i_rms, fsw_hz, dead_time_s, t_junction_c=t,
                  e_tempco_per_k=e_tempco_per_k, **kw)["p_inverter_w"]
        rows.append({"rth_k_per_w": rth, "junction_c": t, "inverter_w": p,
                     "cold_w": cold["p_inverter_w"],
                     "rise_pct": 100.0 * (p / cold["p_inverter_w"] - 1.0)})
    return rows


def bridge_thermal_markdown(rows: list[dict]) -> str:
    out = ["| bridge Rth | junction temperature | inverter loss | rise over 25 C |",
           "| ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f K/W | %.1f C | %.3f W | %+.1f%% |" % (
            r["rth_k_per_w"], r["junction_c"], r["inverter_w"], r["rise_pct"]))
    return "\n".join(out)


#: switching-energy temperature coefficients to sweep, per K: zero (what this package shipped), a
#: gentle SiC-like slope, and a silicon IGBT's several tenths of a percent
E_SW_TEMPCO_SWEEP = (0.0, 0.001, 0.002, 0.005)


def bridge_thermal_tempco_sweep(motor, i_rms: float = 5.0, fsw_hz: float = 20000.0,
                                dead_time_s: float = 0.5e-6, rths=(1.0, 10.0),
                                tempcos=E_SW_TEMPCO_SWEEP, ambient_c: float = 25.0) -> list[dict]:
    """What a switching loss that grows with temperature does to the settled junction.

    The Limits say the switching term carries no temperature of its own, while the conduction term
    does. That asymmetry is a choice, not a measurement: a real device's switching energy rises with
    junction temperature too, by a few tenths of a percent per kelvin, and the coefficient depends on
    the die. So sweep it and report where the junction settles - the fixed point is what a thermal
    design is sized on, and a loss that grows with temperature moves it.
    """
    rows = []
    for tc in tempcos:
        for r in bridge_thermal(motor, i_rms, fsw_hz, dead_time_s, rths=rths, ambient_c=ambient_c,
                                e_tempco_per_k=tc):
            rows.append({"tempco_per_k": tc, "rth_k_per_w": r["rth_k_per_w"],
                         "junction_c": r["junction_c"], "inverter_w": r["inverter_w"],
                         "rise_pct": r["rise_pct"]})
    return rows


def bridge_thermal_tempco_markdown(rows: list[dict]) -> str:
    out = ["| switching-energy tempco | bridge Rth | junction temperature | inverter loss | rise over 25 C |",
           "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.2f %%/K | %.0f K/W | %.1f C | %.3f W | %+.1f%% |" % (
            100.0 * r["tempco_per_k"], r["rth_k_per_w"], r["junction_c"],
            r["inverter_w"], r["rise_pct"]))
    return "\n".join(out)


#: gate resistors to walk, ohm: the range a real gate drive picks between for ringing and EMI
RG_SWEEP_OHM = (2.2, 4.7, 10.0, 22.0, 47.0)


def gate_drive_sweep(motor, i_rms: float = 5.0, fsw_hz: float = 20000.0,
                     rgs=RG_SWEEP_OHM, rds_on_ohm: float = RDS_ON_OHM,
                     qg_c: float = QG_C, qgd_c: float = QGD_C) -> list[dict]:
    """What the gate resistor buys and what it costs, on the same drive.

    The gate drive's own dissipation is one number and it is a rounding error. What is not a rounding
    error is the edge time the resistor sets, because the switching loss is the overlap of voltage and
    current across that edge and nothing else: it is linear in ``Rg``. So the resistor chosen to keep
    the bridge from ringing is the one number that decides whether this drive is conduction- or
    switching-dominated, and the table is both columns side by side.
    """
    vdc = motor["vdc_v"]
    i_peak = i_rms * math.sqrt(2.0)
    i_avg = switching_current_average(motor, i_rms, fsw_hz)
    p_cond = conduction_loss(i_rms, rds_on_ohm,
                             ripple_var_a2=ripple_variance_a2(motor, i_rms, fsw_hz))
    p_gate = gate_charge_loss(fsw_hz, 6, qg_c)
    rows = []
    for rg in rgs:
        t_edge = edge_time_s(rg, qgd_c)
        e_sw = switching_energy_from_edge(vdc, i_avg, t_edge)
        p_sw = 6.0 * fsw_hz * e_sw
        rows.append({"rg_ohm": rg, "edge_s": t_edge, "e_sw_j": e_sw,
                     "p_switch_w": p_sw, "p_gate_w": p_gate, "p_cond_w": p_cond,
                     "p_bridge_w": p_sw + p_cond + p_gate,
                     "gate_share_pct": 100.0 * p_gate / (p_sw + p_cond + p_gate),
                     "crossover_hz": (p_cond / (6.0 * e_sw)) if e_sw > 0.0 else None})
    return rows


def gate_drive_markdown(rows) -> str:
    out = ["| gate resistor | edge time | energy per commutation | switching loss | gate drive loss | conduction | bridge total | gate is | switching takes over at |",
           "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.1f Ohm | %.1f ns | %.1f uJ | %.3f W | %.1f mW | %.3f W | %.3f W | %.1f%% | %.0f kHz |" % (
            r["rg_ohm"], 1e9 * r["edge_s"], 1e6 * r["e_sw_j"], r["p_switch_w"],
            1000.0 * r["p_gate_w"], r["p_cond_w"], r["p_bridge_w"], r["gate_share_pct"],
            r["crossover_hz"] / 1000.0 if r["crossover_hz"] else 0.0))
    return "\n".join(out)


def report(motor_name: str = "5065-hub", i_rms: float = 5.0,
           dead_time_s: float = 0.5e-6) -> dict:
    """The sweep for one example motor, plus the crossing and the loss balance.

    ``dead_time_s`` is the same knob the switching-level model takes, and it is here because the
    diode drop during the dead interval is a loss the bridge pays for every period: half a microsecond
    at 20 kHz is 0.30 W on this motor, a fifth of the conduction loss.
    """
    m = motor_mod.get(motor_name)
    rows = fsw_sweep(m, i_rms, dead_time_s=dead_time_s)
    return {"motor": motor_name, "i_rms": i_rms, "dead_time_s": dead_time_s, "rows": rows,
            "current_sweep": crossover_sweep(m),
            "temperature": temperature_sweep(m, i_rms, dead_time_s=dead_time_s),
            "bridge_thermal": bridge_thermal(m, i_rms, dead_time_s=dead_time_s),
            "crossover_hz": crossover_fsw(m, i_rms),
            "shipped_fsw_hz": 20000.0,
            "assumed": {"rds_on_ohm": RDS_ON_OHM, "e_sw_ref_j": E_SW_REF_J,
                        "v_ref_v": V_REF_V, "i_ref_a": I_REF_A, "vf_v": 0.7}}


def temperature_sweep(motor, i_rms: float = 5.0, fsw_hz: float = 20000.0,
                      temps_c=(25.0, 75.0, 125.0), dead_time_s: float = 0.5e-6,
                      rds_on_ohm: float = RDS_ON_OHM, e_ref_j: float = E_SW_REF_J,
                      vf_v: float = 0.7) -> list[dict]:
    """The same operating point at three junction temperatures, and what the crossing does.

    The module had no temperature in it: the on-resistance and the diode drop were the 25 C values
    whatever the bridge was doing. A device at 125 C has about 40% more on-resistance than the same
    device at 25 C and a diode drop about 0.2 V lower, so the conduction and diode terms move and the
    switching term does not - which is the whole point, because the crossing frequency is the ratio of
    the two. The temperature is an input here, not a solution: a real design closes the loop from
    loss to junction temperature through a thermal resistance and back, and this package has no
    thermal resistance for the bridge.
    """
    rows = []
    for t in temps_c:
        d = drive(motor, i_rms, fsw_hz, dead_time_s, rds_on_ohm, e_ref_j, vf_v,
                  t_junction_c=t)
        rows.append({
            "t_junction_c": t,
            "rds_on_ohm": d["rds_on_ohm"], "vf_v": d["vf_v"],
            "p_conduction_w": d["p_conduction_w"], "p_switching_w": d["p_switching_w"],
            "p_diode_w": d["p_diode_w"], "p_inverter_w": d["p_inverter_w"],
            "efficiency": d["efficiency"],
            "crossover_hz": crossover_fsw(motor, i_rms, rds_on_ohm, e_ref_j, t_junction_c=t),
            "conduction_share_pct": d["conduction_share_pct"],
        })
    return rows


def temperature_markdown(rows) -> str:
    lines = ["| Junction (C) | Rds(on) (mOhm) | Diode drop (V) | Conduction (W) | Switching (W)"
             " | Diode (W) | Bridge (W) | Efficiency | Crossing (kHz) |",
             "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.0f | %.1f | %.3f | %.2f | %.2f | %.3f | %.2f | %.2f%% | %.1f |" % (
            r["t_junction_c"], 1000.0 * r["rds_on_ohm"], r["vf_v"], r["p_conduction_w"],
            r["p_switching_w"], r["p_diode_w"], r["p_inverter_w"], 100.0 * r["efficiency"],
            r["crossover_hz"] / 1000.0))
    return "\n".join(lines)

#: the currents the ripple-peak switching term is priced at, A rms. 0.2 A is where this drive's own
#: 0.70 A peak-to-peak ripple is larger than the reference, which is the case the mean-current model
#: cannot represent at all.
SWITCH_RIPPLE_CURRENTS = (0.2, 0.5, 1.0, 5.0)


def switching_ripple_sweep(motor, currents=SWITCH_RIPPLE_CURRENTS, fsw_hz: float = 20000.0,
                           rds_on_ohm: float = RDS_ON_OHM, e_ref_j: float = E_SW_REF_J) -> list[dict]:
    """What the ripple peaks are worth to the switching term, and whether they move the verdict.

    The Limits say the switching term uses "the current the motor draws rather than the ripple peaks
    it charges at". This prices the difference at one frequency: the mean-current term, the same term
    at the current the commutations actually carry, the ratio, and the conduction loss they are
    compared against - because the question a designer asks is not the size of the term but which of
    the two dominates at the frequency they chose.
    """
    rows = []
    for i in currents:
        d = drive(motor, i, fsw_hz, 0.0, rds_on_ohm, e_ref_j)
        mean_sw = d["p_switching_w"]
        i_avg = switching_current_average(motor, i, fsw_hz)
        ripple_sw = switching_loss(fsw_hz, motor["vdc_v"], i * math.sqrt(2.0), e_ref_j,
                                   i_avg_a=i_avg)
        rows.append({"i_rms": i, "fsw_hz": fsw_hz,
                     "switching_mean_w": mean_sw, "switching_ripple_w": ripple_sw,
                     "ratio": ripple_sw / mean_sw if mean_sw else None,
                     "i_avg_a": i_avg,
                     "i_avg_fundamental_a": (2.0 / math.pi) * i * math.sqrt(2.0),
                     "conduction_w": d["p_conduction_w"],
                     "switching_dominates_mean": mean_sw > d["p_conduction_w"],
                     "switching_dominates_ripple": ripple_sw > d["p_conduction_w"],
                     "crossover_hz": crossover_fsw(motor, i, rds_on_ohm, e_ref_j),
                     "crossover_ripple_hz": crossover_fsw(motor, i, rds_on_ohm, e_ref_j,
                                                          switching_ripple=True)})
    return rows


def switching_ripple_markdown(rows) -> str:
    out = ["| Current (A rms) | Switching, mean current (W) | Switching, ripple peaks (W) | Ratio | Conduction (W) | Crossover (kHz) | With ripple peaks (kHz) | Dominates at 20 kHz |",
           "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for r in rows:
        dominates = ("both" if r["switching_dominates_mean"] and r["switching_dominates_ripple"]
                     else "ripple peaks only" if r["switching_dominates_ripple"]
                     else "neither")
        out.append("| %.1f | %.4f | %.4f | %.2fx | %.4f | %.1f | %.1f | %s |" % (
            r["i_rms"], r["switching_mean_w"], r["switching_ripple_w"], r["ratio"],
            r["conduction_w"], r["crossover_hz"] / 1000.0, r["crossover_ripple_hz"] / 1000.0,
            dominates))
    return "\n".join(out)


# ---- the gate loop's own ringing, which the edge-time model does not have ----------------

#: the gate loop's parasitic inductance, package plus the trace to the driver. A few nanohenries is
#: what a compact layout gives, and it is the number the ringing below is most sensitive to.
GATE_LOOP_NH = 10.0
#: the device's input capacitance, which with the loop inductance sets the gate loop's impedance
GATE_CISS_NF = 3.0


def gate_ring_rows(gate_resistances_ohm=(0.5, 1.0, 2.2, 4.7, 10.0, 22.0),
                   loop_inductance_nh: float = GATE_LOOP_NH,
                   ciss_nf: float = GATE_CISS_NF, drive_v: float = 12.0,
                   rating_v: float = 20.0) -> list[dict]:
    """What the gate resistor does to the gate loop's ringing, which the edge model leaves out.

    The Limits say the gate model has no gate-loop ringing. A gate drive is a step into the device's
    input capacitance through the resistor, and the loop's own inductance sits in series with both,
    so the gate voltage overshoots the drive level by ``1 + exp(-pi z / sqrt(1 - z^2))`` with
    ``z = (Rg / 2) sqrt(Ciss / L)``. The resistor that sets the edge time is the same one that damps
    this, which is why the two are one design decision and not two.
    """
    if loop_inductance_nh <= 0.0 or ciss_nf <= 0.0:
        raise ValueError("an inductance and a capacitance are positive")
    l_h = loop_inductance_nh * 1e-9
    c_f = ciss_nf * 1e-9
    f_hz = 1.0 / (2.0 * math.pi * math.sqrt(l_h * c_f))
    rows = []
    for rg in gate_resistances_ohm:
        zeta = 0.5 * rg * math.sqrt(c_f / l_h)
        if zeta >= 1.0:
            factor = 1.0
        else:
            factor = 1.0 + math.exp(-math.pi * zeta / math.sqrt(1.0 - zeta * zeta))
        peak = drive_v * factor
        rows.append({"rg_ohm": rg, "ring_hz": f_hz, "damping_ratio": zeta,
                     "overshoot_factor": factor, "peak_v": peak,
                     "margin_to_rating": rating_v / peak})
    return rows


def gate_ring_markdown(rows) -> str:
    out = ["| gate resistor | ring frequency | damping ratio | peak gate voltage | against a 20 V rating |",
           "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.1f ohm | %.1f MHz | %.2f | %.1f V | %.2fx |" % (
            r["rg_ohm"], r["ring_hz"] / 1e6, r["damping_ratio"], r["peak_v"],
            r["margin_to_rating"]))
    return "\n".join(out)


#: a current-limited gate driver, and the device's own transfer characteristic, both assumed
GATE_DRIVE_CURRENTS_A = (0.1, 0.2, 0.5, 1.0, 2.0)
VTH_V: float = 3.0
GM_A_PER_V: float = 8.0


def gate_plateau_v(i_a: float, vth_v: float = VTH_V, gm_a_per_v: float = GM_A_PER_V) -> float:
    """The Miller plateau at a drain current: ``Vth + I / gm``.

    A resistor-driven gate sits on this plateau while the drain moves, so the drive voltage left to
    push charge through the resistor is ``Vgs - Vplateau`` - and it shrinks as the current rises. A
    driver that limits its own current does not care: it delivers the same amps at every plateau, so
    the edge time it produces is the same at every load. That is the difference the resistor model in
    this file cannot express, and it is the one the gate-drive section of the README could not price.
    """
    if i_a < 0.0:
        raise ValueError("a drain current is not negative")
    return vth_v + i_a / gm_a_per_v


def edge_time_from_current_s(i_drive_a: float, qgd_c: float = QGD_C) -> float:
    """A current-limited driver: ``t = Qgd / I``, and nothing else in it."""
    if i_drive_a <= 0.0:
        raise ValueError("a drive current is positive")
    return qgd_c / i_drive_a


def equivalent_rg_ohm(i_drive_a: float, vgs_v: float = VGS_V,
                      v_plateau_v: float = V_PLATEAU_V) -> float:
    """The resistor that would give the same edge time: ``(Vgs - Vplateau) / I``.

    This is why the two driver models agree at one operating point and diverge at every other: the
    equivalent resistance is not a constant, it is the plateau's own voltage divided by the drive
    current, and the plateau moves with the load.
    """
    if i_drive_a <= 0.0:
        raise ValueError("a drive current is positive")
    return (vgs_v - v_plateau_v) / i_drive_a


def gate_current_rows(currents=GATE_DRIVE_CURRENTS_A, i_load_a: float = 10.0,
                      rg_ohm: float = RG_REF_OHM, qgd_c: float = QGD_C, vgs_v: float = VGS_V,
                      vth_v: float = VTH_V, gm_a_per_v: float = GM_A_PER_V,
                      vdc_v: float = 16.8) -> list[dict]:
    """The same bridge driven through a resistor and driven by a current source.

    One row per drive current, at one load: the edge time each model gives, the resistor that would
    match the current-limited one, and the commutation energy each burns. The resistor column is
    evaluated at the plateau the load actually produces, which is the whole reason the two differ.
    """
    rows = []
    v_plateau = gate_plateau_v(i_load_a, vth_v, gm_a_per_v)
    for i_drive in currents:
        t_resistor = edge_time_s(rg_ohm, qgd_c, vgs_v, v_plateau)
        t_current = edge_time_from_current_s(i_drive, qgd_c)
        rows.append({"i_drive_a": i_drive, "edge_resistor_s": t_resistor,
                     "edge_current_s": t_current,
                     "rg_equivalent_ohm": equivalent_rg_ohm(i_drive, vgs_v, v_plateau),
                     "e_resistor_j": switching_energy_from_edge(vdc_v, i_load_a, t_resistor),
                     "e_current_j": switching_energy_from_edge(vdc_v, i_load_a, t_current)})
    return rows


def gate_load_rows(loads=(1.0, 5.0, 10.0, 20.0), rg_ohm: float = RG_REF_OHM,
                   i_drive_a: float = 0.5, qgd_c: float = QGD_C, vgs_v: float = VGS_V,
                   vth_v: float = VTH_V, gm_a_per_v: float = GM_A_PER_V,
                   vdc_v: float = 16.8) -> list[dict]:
    """And the same two drivers across the load, which is where the resistor one comes apart."""
    rows = []
    for i in loads:
        v_plateau = gate_plateau_v(i, vth_v, gm_a_per_v)
        t_resistor = edge_time_s(rg_ohm, qgd_c, vgs_v, v_plateau)
        t_current = edge_time_from_current_s(i_drive_a, qgd_c)
        rows.append({"i_load_a": i, "plateau_v": v_plateau,
                     "edge_resistor_s": t_resistor, "edge_current_s": t_current,
                     "slower_by_pct": 100.0 * (t_resistor / t_current - 1.0)})
    return rows


def gate_current_markdown(rows, load_rows) -> str:
    out = ["| drive current | edge, current-limited | edge, 10 ohm and this plateau | equivalent Rg | energy, current | energy, resistor |",
           "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.1f A | %.1f ns | %.1f ns | %.1f ohm | %.1f uJ | %.1f uJ |" % (
            r["i_drive_a"], 1e9 * r["edge_current_s"], 1e9 * r["edge_resistor_s"],
            r["rg_equivalent_ohm"], 1e6 * r["e_current_j"], 1e6 * r["e_resistor_j"]))
    out.append("")
    out.append("| drain current | plateau | edge, 10 ohm | edge, 0.5 A driver | the resistor is slower by |")
    out.append("| ---: | ---: | ---: | ---: | ---: |")
    for r in load_rows:
        out.append("| %.0f A | %.1f V | %.1f ns | %.1f ns | %+.0f%% |" % (
            r["i_load_a"], r["plateau_v"], 1e9 * r["edge_resistor_s"],
            1e9 * r["edge_current_s"], r["slower_by_pct"]))
    return "\n".join(out)
