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

Neither has a temperature in it, both use the current the motor draws rather than the ripple inside a
period, and the reference energy is an assumed device rather than a measured one. Those are the
limits, stated where they belong.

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


def conduction_loss(i_rms: float, rds_on_ohm: float = RDS_ON_OHM, phases: int = 3) -> float:
    """Bridge conduction loss, W: one device per phase at any instant, so ``3 rds i_rms^2``."""
    return phases * rds_on_ohm * i_rms * i_rms


def switching_energy(vdc_v: float, i_a: float, e_ref_j: float = E_SW_REF_J,
                     v_ref_v: float = V_REF_V, i_ref_a: float = I_REF_A) -> float:
    """Energy of one commutation, J, scaled from the reference device by volts and amps."""
    return e_ref_j * (abs(vdc_v) / v_ref_v) * (abs(i_a) / i_ref_a)


def switching_loss(fsw_hz: float, vdc_v: float, i_peak_a: float, e_ref_j: float = E_SW_REF_J,
                   v_ref_v: float = V_REF_V, i_ref_a: float = I_REF_A, devices: int = 6) -> float:
    """Bridge switching loss for a sinusoidal current, W.

    ``devices`` transitions per period - six for a three-phase bridge - and the current averaged over
    a period as ``(2/pi) i_peak``, which is what a sine spends its time at.
    """
    i_avg = (2.0 / math.pi) * abs(i_peak_a)
    return devices * fsw_hz * switching_energy(vdc_v, i_avg, e_ref_j, v_ref_v, i_ref_a)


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
          vf_v: float = 0.7, modulation: float = 0.85) -> dict:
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
    p_cond = conduction_loss(i_rms, rds_on_ohm)
    p_sw = switching_loss(fsw_hz, vdc, i_peak, e_ref_j)
    p_diode = diode_loss(i_rms, fsw_hz, dead_time_s, vf_v)
    p_inv = p_cond + p_sw + p_diode
    p_in = p_out + p_cu + p_inv
    return {"i_rms": i_rms, "i_peak_a": i_peak, "fsw_hz": fsw_hz, "dead_time_s": dead_time_s,
            "rds_on_ohm": rds_on_ohm, "modulation": modulation,
            "wm_rad_s": wm, "rpm": wm * 60.0 / (2.0 * math.pi),
            "p_out_w": p_out, "p_copper_w": p_cu, "p_conduction_w": p_cond,
            "p_switching_w": p_sw, "p_diode_w": p_diode, "p_inverter_w": p_inv,
            "p_in_w": p_in, "efficiency": p_out / p_in if p_in else None,
            "inverter_share_pct": 100.0 * p_inv / p_in if p_in else None,
            "conduction_share_pct": 100.0 * p_cond / p_inv if p_inv else None}


def crossover_fsw(motor, i_rms: float, rds_on_ohm: float = RDS_ON_OHM,
                  e_ref_j: float = E_SW_REF_J) -> float:
    """The switching frequency at which switching loss equals conduction loss, Hz.

    ``3 rds i_rms^2 = 6 fsw k vdc (2/pi) i_peak`` solved for ``fsw``: below it the bridge is paying
    for resistance, above it for transitions.
    """
    k = e_ref_j / (V_REF_V * I_REF_A)
    i_peak = i_rms * math.sqrt(2.0)
    per_hz = 6.0 * k * motor["vdc_v"] * (2.0 / math.pi) * i_peak
    return conduction_loss(i_rms, rds_on_ohm) / per_hz if per_hz else float("inf")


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
            "crossover_hz": crossover_fsw(m, i_rms),
            "shipped_fsw_hz": 20000.0,
            "assumed": {"rds_on_ohm": RDS_ON_OHM, "e_sw_ref_j": E_SW_REF_J,
                        "v_ref_v": V_REF_V, "i_ref_a": I_REF_A, "vf_v": 0.7}}
