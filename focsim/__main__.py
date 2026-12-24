"""Command line: design the loops, run the checks, write the result files.

    python3 -m focsim design          # print the design table for the example motors
    python3 -m focsim report          # write results/*.json and results/design.md
    python3 -m focsim tune --resistance-mohm 120 --inductance-uh 45 --ke 0.00584 \
        --inertia 5e-6 --vdc 16.8          # design for your own motor
    python3 -m focsim autotune             # identify R and L from a recorded voltage step
"""
import math
import argparse
import json
import os
import textwrap

from . import losses, adapt, autotune, cascade, coupling, encoder, fieldweakening, loops, metrics, motor as motor_mod, sensing, sim, switching, thermal_estimate, winding

# Chosen design targets, not tuned per run: a current loop at 1 kHz or below, and a
# speed loop ten times slower. Both stay well under the 20 kHz control rate.
CURRENT_BW_HZ = {"2207-drone": 1000.0, "5065-hub": 800.0, "servo-small": 500.0}
SPEED_BW_RATIO = 10.0
FSW_HZ = 20000.0
DELAY_SAMPLES = 2.0          # control periods of transport delay, see loops.current_loop
OVERSHOOT_TARGET_PCT = 10.0


def max_bandwidth_with_overshoot(motor, limit_pct=OVERSHOOT_TARGET_PCT, top_hz=2500.0,
                                 step_hz=50.0, fsw=FSW_HZ, delay_samples=DELAY_SAMPLES):
    """Highest simulated bandwidth whose step response stays under an overshoot limit.

    This is a simulated result, not an analytic one: it includes the sampling, the
    transport delay and the voltage limit exactly as the rest of the tool does.

    ``fsw`` and ``delay_samples`` are what the control rate costs: the delay is counted in control
    periods, so a slower loop also waits longer in seconds. ``rate_sweep`` walks that pair.
    """
    best = None
    bw = 50.0
    while bw <= top_hz:
        run = sim.sim_current_step(motor, bw, i_ref=5.0, t_end=0.004, fsw=fsw,
                                   delay_samples=int(delay_samples))
        sm = metrics.step_metrics(run["trace"], "i", 5.0)
        if (sm.get("overshoot_pct") or 0.0) <= limit_pct:
            best = bw
        bw += step_hz
    if best is None:
        return {"bandwidth_hz": None, "voltage_limited": None}
    run = sim.sim_current_step(motor, best, i_ref=5.0, t_end=0.004, fsw=fsw,
                               delay_samples=int(delay_samples))
    peak = max(abs(p["v"]) for p in run["trace"])
    return {"bandwidth_hz": best, "voltage_limited": peak >= motor["vmax"] - 1e-9}


#: control rates the rate sweep walks, Hz - the 20 kHz design and three cheaper drives
RATE_SWEEP_HZ = (20000.0, 10000.0, 5000.0, 2500.0)


def rate_sweep(motor, rates_hz=RATE_SWEEP_HZ, limit_pct=OVERSHOOT_TARGET_PCT, top_hz=1500.0,
               step_hz=50.0, delay_samples=DELAY_SAMPLES):
    """What the control rate costs the current loop, at the same two periods of delay.

    The delay is in control periods, so a slower loop waits longer in seconds and the phase it
    costs grows with it. This walks the rate and reports the highest bandwidth that still holds
    the overshoot limit, with the margin at that bandwidth and the delay-bandwidth product.
    """
    rows = []
    for fsw in rates_hz:
        delay_s = delay_samples / fsw
        best = max_bandwidth_with_overshoot(motor, limit_pct=limit_pct, top_hz=top_hz,
                                            step_hz=step_hz, fsw=fsw,
                                            delay_samples=delay_samples)
        bw = best["bandwidth_hz"]
        row = {"fsw_hz": fsw, "delay_us": delay_s * 1e6, "bandwidth_hz": bw,
               "voltage_limited": best["voltage_limited"],
               "delay_bandwidth_product": None, "phase_margin_deg": None}
        if bw:
            pi = loops.current_pi(motor, bw)
            tf = lambda w: loops.current_loop(motor, pi["Kp"], pi["Ki"], w, delay_s=delay_s)
            row["phase_margin_deg"] = loops.margins(tf)["phase_margin_deg"]
            row["delay_bandwidth_product"] = bw * delay_s
        rows.append(row)
    return {"motor": motor.get("label", motor.get("name")), "limit_pct": limit_pct,
            "step_hz": step_hz, "delay_samples": delay_samples, "rows": rows}


def rate_sweep_markdown(sweep):
    lines = ["| control rate | delay | max bandwidth at %.0f%% overshoot | margin there "
             "| bw x delay |" % sweep["limit_pct"],
             "| --- | --- | --- | --- | --- |"]
    for r in sweep["rows"]:
        lines.append("| %.1f kHz | %.0f us | %.0f Hz | %.1f deg | %.3f |"
                     % (r["fsw_hz"] / 1000.0, r["delay_us"], r["bandwidth_hz"],
                        r["phase_margin_deg"], r["delay_bandwidth_product"]))
    return "\n".join(lines)


def design_one(name, current_bw=None):
    m = motor_mod.get(name)
    wc = CURRENT_BW_HZ.get(name, 800.0) if current_bw is None else current_bw
    delay_s = DELAY_SAMPLES / FSW_HZ
    ci = loops.current_pi(m, wc)
    tf_ideal = lambda s: loops.current_loop(m, ci["Kp"], ci["Ki"], s)
    tf_i = lambda s: loops.current_loop(m, ci["Kp"], ci["Ki"], s, delay_s=delay_s)
    mi = loops.margins(tf_i)
    mi_ideal = loops.margins(tf_ideal)
    bw_i = loops.closed_loop_bandwidth(tf_i)

    run = sim.sim_current_step(m, wc, i_ref=5.0, t_end=0.004, fsw=FSW_HZ,
                               delay_samples=int(DELAY_SAMPLES))
    sm = metrics.step_metrics(run["trace"], "i", 5.0)
    peak_v = max(abs(p["v"]) for p in run["trace"])

    ws = wc / SPEED_BW_RATIO
    si = loops.speed_pi(m, ws)
    tf_s = lambda s: loops.speed_loop(m, si["Kp"], si["Ki"], s, wc, delay_s=delay_s)
    ms = loops.margins(tf_s)
    bw_s = loops.closed_loop_bandwidth(tf_s)

    w_ref = 100.0
    srun = sim.sim_speed_step(m, wc, ws, w_ref=w_ref, t_end=0.30, i_max=10.0,
                              load_torque_step=0.02, load_step_time=0.15, fsw=FSW_HZ,
                              delay_samples=int(DELAY_SAMPLES))
    ss = metrics.step_metrics([p for p in srun["trace"] if p["t"] <= 0.15], "w", w_ref)
    dip = metrics.disturbance_dip(srun["trace"], "w", w_ref, 0.15)

    return {
        "name": name,
        "label": m["label"],
        "motor": {k: m[k] for k in ("R_ohm", "L_uh", "ke", "J_kgm2", "B_nms", "vdc_v", "pole_pairs")},
        "vmax_v": m["vmax"],
        "current_loop": {
            "design_bandwidth_hz": wc,
            "Kp_v_per_a": ci["Kp"],
            "Ki_v_per_a_s": ci["Ki"],
            "predicted_bandwidth_hz": bw_i,
            "phase_margin_ideal_deg": mi_ideal["phase_margin_deg"],
            "phase_margin_deg": mi["phase_margin_deg"],
            "gain_margin_db": mi["gain_margin_db"],
            "crossover_hz": mi["crossover_hz"],
            "delay_s": delay_s,
            "rise_s": sm.get("rise_s"),
            "overshoot_pct": sm.get("overshoot_pct"),
            "settling_s": sm.get("settling_s"),
            "final_error_a": sm.get("error"),
            "peak_voltage_v": peak_v,
            "voltage_limited": peak_v >= m["vmax"] - 1e-9,
            "max_bandwidth_10pct_overshoot": max_bandwidth_with_overshoot(m),
        },
        "speed_loop": {
            "design_bandwidth_hz": ws,
            "Kp_a_per_rad_s": si["Kp"],
            "Ki_a_per_rad": si["Ki"],
            "predicted_bandwidth_hz": bw_s,
            "phase_margin_deg": ms["phase_margin_deg"],
            "gain_margin_db": ms["gain_margin_db"],
            "rise_s": ss.get("rise_s"),
            "overshoot_pct": ss.get("overshoot_pct"),
            "settling_s": ss.get("settling_s"),
            "load_dip_pct": dip.get("dip_pct"),
            "load_recovery_s": dip.get("recovery_s"),
        },
    }


def motor_from_args(args):
    """Build the same motor dict the example sets produce, from values on the command line."""
    m = {
        "name": "custom",
        "label": args.label,
        "R_ohm": args.resistance_mohm / 1000.0,
        "L_uh": args.inductance_uh,
        "ke": args.ke,
        "J_kgm2": args.inertia,
        "B_nms": args.friction,
        "vdc_v": args.vdc,
        "pole_pairs": args.pole_pairs,
    }
    m["L"] = m["L_uh"] * 1e-6
    m["R"] = m["R_ohm"]
    m["vmax"] = m["vdc_v"] / 3 ** 0.5
    m["kt"] = m["ke"]
    m["J"] = m["J_kgm2"]
    m["B"] = m["B_nms"]
    return m


def cmd_tune(args):
    """Design the current loop for a motor given on the command line, at a chosen overshoot.

    The bandwidth is not asked for: it is the highest one the simulation keeps under the
    overshoot target, which is the question a person actually has. Voltage limiting is
    reported, not hidden, because at high bandwidth the step runs into the bus.
    """
    m = motor_from_args(args)
    best = max_bandwidth_with_overshoot(m, limit_pct=args.overshoot,
                                        top_hz=args.max_bandwidth, step_hz=args.step_hz)
    if best["bandwidth_hz"] is None:
        print("no bandwidth up to %.0f Hz keeps overshoot under %.1f%% on this motor."
              % (args.max_bandwidth, args.overshoot))
        run = sim.sim_current_step(m, args.step_hz, i_ref=args.current, t_end=0.004,
                                   fsw=FSW_HZ, delay_samples=int(DELAY_SAMPLES))
        sm = metrics.step_metrics(run["trace"], "i", args.current)
        print("at %.0f Hz the simulated overshoot is %.1f%%, so the voltage limit or the "
              "delay is already dominant." % (args.step_hz, sm.get("overshoot_pct") or 0.0))
        return None

    bw = best["bandwidth_hz"]
    delay_s = DELAY_SAMPLES / FSW_HZ
    ci = loops.current_pi(m, bw)
    tf = lambda s: loops.current_loop(m, ci["Kp"], ci["Ki"], s, delay_s=delay_s)
    mi = loops.margins(tf)
    mi_ideal = loops.margins(lambda s: loops.current_loop(m, ci["Kp"], ci["Ki"], s))
    run = sim.sim_current_step(m, bw, i_ref=args.current, t_end=0.004, fsw=FSW_HZ,
                               delay_samples=int(DELAY_SAMPLES))
    sm = metrics.step_metrics(run["trace"], "i", args.current)
    peak_v = max(abs(p["v"]) for p in run["trace"])
    out = {
        "motor": m["label"],
        "bandwidth_hz": bw,
        "Kp_v_per_a": ci["Kp"],
        "Ki_v_per_a_s": ci["Ki"],
        "phase_margin_ideal_deg": mi_ideal["phase_margin_deg"],
        "phase_margin_deg": mi["phase_margin_deg"],
        "gain_margin_db": mi["gain_margin_db"],
        "rise_s": sm.get("rise_s"),
        "overshoot_pct": sm.get("overshoot_pct"),
        "settling_s": sm.get("settling_s"),
        "peak_voltage_v": peak_v,
        "vmax_v": m["vmax"],
        "voltage_limited": peak_v >= m["vmax"] - 1e-9,
        "overshoot_target_pct": args.overshoot,
        "step_current_a": args.current,
        "delay_s": delay_s,
    }
    if args.json:
        print(json.dumps(out, indent=1))
        return out
    print("motor            %s" % out["motor"])
    print("bus              %.1f V DC, so the linear limit is %.2f V" % (m["vdc_v"], m["vmax"]))
    print("delay            %.0f us (%.0f control periods at %.0f kHz)"
          % (delay_s * 1e6, DELAY_SAMPLES, FSW_HZ / 1000))
    print("")
    print("recommended      %.0f Hz current loop, the fastest that stays under %.1f%% overshoot"
          % (bw, args.overshoot))
    print("gains            Kp = %.5f V/A    Ki = %.1f V/(A s)" % (ci["Kp"], ci["Ki"]))
    print("phase margin     %.1f deg with the delay (%.1f deg without)"
          % (mi["phase_margin_deg"] or 0.0, mi_ideal["phase_margin_deg"] or 0.0))
    print("gain margin      %s" % (("%.1f dB" % mi["gain_margin_db"]) if mi["gain_margin_db"] else "none"))
    print("simulated step   %s A: rise %s us, overshoot %.1f%%, settle %s us"
          % (args.current,
             ("%.0f" % (sm["rise_s"] * 1e6)) if sm.get("rise_s") else "n/a",
             sm.get("overshoot_pct") or 0.0,
             ("%.0f" % (sm["settling_s"] * 1e6)) if sm.get("settling_s") else "n/a"))
    print("voltage          peak %.2f V of %.2f V available%s"
          % (peak_v, m["vmax"], ", so this design is voltage limited" if out["voltage_limited"] else ""))
    print("")
    print("Simulated, not measured. The motor parameters are yours, the model is the one in "
          "this repository.")
    return out


def cmd_coupling(args):
    """What the missing d axis would do at the speeds this motor's bus can actually reach."""
    m = motor_mod.get(args.motor)
    if args.clamp_effect:
        rep = coupling.clamp_effect(m, bandwidth_hz=args.bandwidth, iq_ref=args.current)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(coupling.clamp_effect_markdown(rep))
        return rep
    if args.d_ref:
        rep = coupling.hold_reference(m, id_refs=tuple(args.d_ref), bandwidth_hz=args.bandwidth,
                                      iq_ref=args.current)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(coupling.hold_reference_markdown(rep))
        return rep
    if args.sweep_limits:
        rep = coupling.limit_sweep(m, current_bandwidth_hz=args.bandwidth,
                                   load_torque_step=args.load)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(coupling.limit_sweep_markdown(rep))
        return rep
    if args.speed:
        rep = coupling.speed_comparison(m, current_bandwidth_hz=args.bandwidth,
                                        i_max=args.limit, load_torque_step=args.load)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(coupling.speed_markdown(rep))
        return rep
    print(coupling.report(m, bandwidth_hz=args.bandwidth, iq_ref=args.current))
    return None


def cmd_design(args):
    if getattr(args, "rate_sweep", False):
        sweep = rate_sweep(motor_mod.get(args.rate_motor), rates_hz=tuple(args.rates),
                           top_hz=args.rate_top, step_hz=args.rate_step_hz)
        if args.json:
            print(json.dumps(sweep, indent=2))
        else:
            print("Highest current-loop bandwidth under a %.0f%% overshoot limit at four control "
                  "rates, %s, %.0f control periods of transport delay:" %
                  (sweep["limit_pct"], sweep["motor"], sweep["delay_samples"]))
            print()
            print(rate_sweep_markdown(sweep))
        return sweep
    rows = [design_one(n) for n in motor_mod.EXAMPLES]
    print("%-13s %7s %8s %8s %8s %8s %7s %8s %9s" %
          ("motor", "bw Hz", "Kp", "Ki", "PM ideal", "PM real", "over %", "max bw", "speed bw"))
    for r in rows:
        c = r["current_loop"]
        print("%-13s %7.0f %8.4f %8.1f %8.1f %8.1f %7.1f %8.0f %9.0f" % (
            r["name"], c["design_bandwidth_hz"], c["Kp_v_per_a"], c["Ki_v_per_a_s"],
            c["phase_margin_ideal_deg"] or 0.0, c["phase_margin_deg"] or 0.0,
            c["overshoot_pct"] or 0.0, c["max_bandwidth_10pct_overshoot"]["bandwidth_hz"] or 0.0,
            r["speed_loop"]["predicted_bandwidth_hz"] or 0.0))
    return rows


def cmd_report(args):
    out = args.out
    os.makedirs(out, exist_ok=True)
    rows = [design_one(n) for n in motor_mod.EXAMPLES]
    with open(os.path.join(out, "design.json"), "w") as fh:
        json.dump({"convention": {
            "ke": "V per mechanical rad/s", "kt": "= ke, N*m/A", "iq": "peak phase current, A",
            "vmax": "Vdc/sqrt(3), space-vector linear limit", "control_rate_hz": FSW_HZ,
            "speed_loop_rate_hz": FSW_HZ / 10.0, "delay_samples": DELAY_SAMPLES,
            "overshoot_target_pct": OVERSHOOT_TARGET_PCT,
        }, "motors": rows}, fh, indent=1)

    # windup: same motor, pushed hard enough that the voltage limit bites.
    # Three answers to the same nonlinearity, plus the tracking time constant swept, because
    # back-calculation's whole behaviour is decided by that one number.
    m = motor_mod.get("2207-drone")
    wind = {"i_ref": 20.0, "vmax": 4.9, "bandwidth_hz": 1000.0,
            "bus_note": "8.5 V bus, so Vdc/sqrt(3) = 4.9 V",
            "strategies": ["none", "conditional", "backcalc"],
            "tracking_note": "backcalc tracking time constant, as a multiple of Kp/Ki = L/R"}
    pi = loops.current_pi(m, wind["bandwidth_hz"])
    tt_unit = pi["Kp"] / pi["Ki"]
    for key, aw, tt in (("none", False, None),
                        ("conditional", True, None),
                        ("backcalc", "backcalc", tt_unit)):
        run = sim.sim_current_step(m, wind["bandwidth_hz"], i_ref=20.0, t_end=0.004,
                                   anti_windup=aw, vmax=wind["vmax"], tracking_s=tt,
                                   fsw=FSW_HZ, delay_samples=int(DELAY_SAMPLES))
        sm = metrics.step_metrics(run["trace"], "i", 20.0)
        wind[key] = {
            "anti_windup": key,
            "tracking_s": tt,
            "trace": [{"t": p["t"], "i": p["i"], "v": p["v"], "u": p["u"]}
                      for p in run["trace"][::2]],
            "overshoot_pct": sm.get("overshoot_pct"),
            "settling_s": sm.get("settling_s"),
            "rise_s": sm.get("rise_s"),
            "peak_a": max(p["i"] for p in run["trace"]),
        }
    # the current clamp: what it can and cannot do, against the physical bound vmax*Td/L
    bound = sim.unavoidable_overshoot_a(m, vmax=wind["vmax"], delay_samples=int(DELAY_SAMPLES),
                                        fsw=FSW_HZ)
    clamped = sim.sim_current_step(m, wind["bandwidth_hz"], i_ref=20.0, t_end=0.004,
                                   anti_windup="backcalc", tracking_s=tt_unit, vmax=wind["vmax"],
                                   current_limit_a=10.0, fsw=FSW_HZ,
                                   delay_samples=int(DELAY_SAMPLES))
    csm = metrics.step_metrics(clamped["trace"], "i", 20.0)
    wind["clamped"] = {
        "i_ref": 20.0, "limit_a": 10.0,
        "trace": [{"t": p["t"], "i": p["i"], "v": p["v"], "u": p["u"]}
                  for p in clamped["trace"][::2]],
        "peak_a": max(p["i"] for p in clamped["trace"]),
        "final_a": clamped["trace"][-1]["i"],
        "settling_s": csm.get("settling_s"),
        "unavoidable_overshoot_a": bound,
        "limit_plus_bound_a": 10.0 + bound,
    }
    wind["tracking_sweep"] = []
    for mult in (0.1, 0.25, 0.5, 1.0, 2.0, 4.0):
        run = sim.sim_current_step(m, wind["bandwidth_hz"], i_ref=20.0, t_end=0.004,
                                   anti_windup="backcalc", vmax=wind["vmax"],
                                   tracking_s=mult * tt_unit, fsw=FSW_HZ,
                                   delay_samples=int(DELAY_SAMPLES))
        sm = metrics.step_metrics(run["trace"], "i", 20.0)
        wind["tracking_sweep"].append({
            "tracking_over_kp_ki": mult,
            "overshoot_pct": sm.get("overshoot_pct"),
            "settling_s": sm.get("settling_s"),
            "peak_a": max(p["i"] for p in run["trace"]),
        })
    with open(os.path.join(out, "windup.json"), "w") as fh:
        json.dump(wind, fh, indent=1)

    # bandwidth sweep on the same motor: where the loop stops being well behaved
    sweep = {"motor": "2207-drone", "vmax": m["vmax"], "delay_s": DELAY_SAMPLES / FSW_HZ, "points": []}
    for bw in (100, 200, 300, 400, 500, 600, 700, 800, 1000, 1200, 1500, 2000, 2500):
        ci = loops.current_pi(m, bw)
        tf = lambda s, ci=ci: loops.current_loop(m, ci["Kp"], ci["Ki"], s, delay_s=sweep["delay_s"])
        mi = loops.margins(tf)
        run = sim.sim_current_step(m, bw, i_ref=5.0, t_end=0.004, fsw=FSW_HZ,
                                   delay_samples=int(DELAY_SAMPLES))
        sm = metrics.step_metrics(run["trace"], "i", 5.0)
        sweep["points"].append({
            "bandwidth_hz": bw,
            "phase_margin_deg": mi["phase_margin_deg"],
            "overshoot_pct": sm.get("overshoot_pct"),
            "rise_s": sm.get("rise_s"),
            "peak_current_a": max(p["i"] for p in run["trace"]),
        })
    with open(os.path.join(out, "sweep.json"), "w") as fh:
        json.dump(sweep, fh, indent=1)

    # speed loop traces, downsampled for storage
    # the figure shows the 2207 only: the hub motor has so much inertia that a 100 rad/s
    # step takes most of a second, and one time axis cannot show both honestly
    speed = {"w_ref": 100.0, "load_step_time": 0.15, "motors": {}}
    for name in ("2207-drone",):
        mm = motor_mod.get(name)
        wc = CURRENT_BW_HZ[name]
        ws = wc / SPEED_BW_RATIO
        run = sim.sim_speed_step(mm, wc, ws, w_ref=100.0, t_end=0.30, i_max=10.0,
                                 load_torque_step=0.02, load_step_time=0.15, fsw=FSW_HZ,
                                 delay_samples=int(DELAY_SAMPLES))
        speed["motors"][name] = {
            "speed_bandwidth_hz": ws,
            "trace": [{"t": p["t"], "w": p["w"], "i": p["i"]} for p in run["trace"][::10]],
        }
    with open(os.path.join(out, "speed_step.json"), "w") as fh:
        json.dump(speed, fh, indent=1)

    # the cascade ratio: what the 10:1 design rule is worth, in margin and in the time domain
    cas = cascade.report(motor_mod.get("2207-drone"), "2207-drone", current_bandwidth_hz=1000.0)
    with open(os.path.join(out, "cascade.json"), "w") as fh:
        json.dump(cas, fh, indent=1)

    # identification from a recorded step: what a fit costs the design it produces
    tune = autotune.report(motor_mod.EXAMPLES, bandwidth_hz=800.0,
                           noise_levels=(0.0, 0.02, autotune.NOISE_A, 0.1), seeds=10)
    with open(os.path.join(out, "autotune.json"), "w") as fh:
        json.dump(tune, fh, indent=1)

    with open(os.path.join(out, "design.md"), "w") as fh:
        fh.write("# focsim design report\n\n")
        fh.write("Generated by `python3 -m focsim report`. Simulation, not measurement: no bench, "
                 "no drive, no motor was run. Motor parameters are example sets, not measurements.\n\n")
        fh.write("Current loop is designed for zero cancellation (Kp = L*wc, Ki = R*wc). "
                 "The delay column is two 20 kHz control periods, i.e. 100 us.\n\n")
        fh.write("| motor | R (mOhm) | L (uH) | ke | Vdc | bw | Kp | Ki | PM ideal | PM with delay | "
                 "rise | overshoot | max bw at %d%% overshoot | speed bw | load dip |\n" % OVERSHOOT_TARGET_PCT)
        fh.write("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n")
        for r in rows:
            c, s = r["current_loop"], r["speed_loop"]
            fh.write("| %s | %.0f | %.0f | %.4f | %.0f | %.0f Hz | %.4f | %.1f | %s | %s | %s | %.1f%% | %s | %.0f Hz | %s |\n" % (
                r["label"], r["motor"]["R_ohm"] * 1000, r["motor"]["L_uh"], r["motor"]["ke"],
                r["motor"]["vdc_v"], c["design_bandwidth_hz"], c["Kp_v_per_a"], c["Ki_v_per_a_s"],
                ("%.1f deg" % c["phase_margin_ideal_deg"]) if c["phase_margin_ideal_deg"] else "none",
                ("%.1f deg" % c["phase_margin_deg"]) if c["phase_margin_deg"] else "none",
                ("%.0f us" % (c["rise_s"] * 1e6)) if c["rise_s"] else "n/a",
                c["overshoot_pct"] or 0.0,
                ("%.0f Hz%s" % (c["max_bandwidth_10pct_overshoot"]["bandwidth_hz"],
                                " (voltage limited)" if c["max_bandwidth_10pct_overshoot"]["voltage_limited"] else ""))
                if c["max_bandwidth_10pct_overshoot"]["bandwidth_hz"] else "none",
                s["design_bandwidth_hz"],
                ("%.1f%%" % s["load_dip_pct"]) if s["load_dip_pct"] is not None else "n/a"))
        fh.write("\nEvery number above is a simulation output.\n")
    print("wrote", out)
    for r in rows:
        c = r["current_loop"]
        print(r["name"], "PM", round(c["phase_margin_deg"] or 0, 1),
              "rise_us", round((c["rise_s"] or 0) * 1e6, 1),
              "over", round(c["overshoot_pct"] or 0, 1),
              "max_bw", c["max_bandwidth_10pct_overshoot"])
    return rows


def cmd_fieldweakening(args):
    """What a negative d-axis current buys above base speed, and what it costs in current."""
    mo = motor_mod.get(args.motor)
    if args.sat_sweep:
        eff = fieldweakening.saturation_effect(mo, iq_a=args.current, imax_a=args.imax)
        if args.json:
            print(json.dumps(eff, indent=1))
            return eff
        print(fieldweakening.to_markdown_saturation(eff))
        return eff
    if args.i_sat is not None:
        mo["i_sat_a"] = args.i_sat
    if args.sim_hold:
        sim_rep = fieldweakening.sim_hold(mo, iq_a=args.current, imax_a=args.imax,
                                          bandwidth_hz=args.bandwidth)
        if args.json:
            print(json.dumps(sim_rep, indent=1))
            return sim_rep
        print(fieldweakening.sim_hold_markdown(sim_rep))
        return sim_rep
    rep = fieldweakening.report(mo, args.motor, iq_a=args.current, imax_a=args.imax)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(fieldweakening.to_markdown(rep))
    print("")
    print("Steady state only: the dq voltage equations, not a simulation. What the gain turns on is "
          "L*id*p/ke, the fraction of the magnet flux the d-axis current cancels: the outrunners have "
          "enough of it to buy tens of percent, and the high-resistance servo has almost none. The id "
          "current is the part that costs, because it comes out of the same circle as iq.")
    return rep


def cmd_adapt(args):
    """The fixed design and a scheduled one at the same sagged bus."""
    mo = motor_mod.get(args.motor)
    if args.hot:
        wm = args.speed_rpm * 2.0 * 3.141592653589793 / 60.0
        kw = {} if args.ke_alpha is None else {"ke_alpha": args.ke_alpha}
        rep = adapt.hot_sweep(mo, temps=tuple(args.temps), bandwidth_hz=args.bandwidth,
                              i_ref=args.current, wm=wm, t_end=args.t_end, **kw)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(adapt.hot_markdown(rep, args.motor, t_end=args.t_end))
        return rep
    rep = adapt.sweep(mo, args.bandwidth, buses=tuple(args.buses), i_ref=args.current,
                      t_end=args.t_end)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(adapt.to_markdown(rep, args.motor, t_end=args.t_end))
    return rep


def cmd_cascade(args):
    """What the speed/current bandwidth ratio costs, in margin and in the time domain."""
    mo = motor_mod.get(args.motor)
    if args.small_step:
        inner = cascade.inner_response_rows(mo, current_bandwidth_hz=args.current_bandwidth)
        rows = cascade.small_step_rows(mo, current_bandwidth_hz=args.current_bandwidth,
                                       ratios=tuple(args.ratios), i_max=args.imax)
        rep = {"motor": args.motor, "current_bandwidth_hz": args.current_bandwidth,
               "inner": inner, "rows": rows}
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(cascade.inner_response_markdown(inner))
        print("")
        print(cascade.small_step_markdown(rows, current_bandwidth_hz=args.current_bandwidth))
        worst = rows[0]
        print("")
        print("The margin column is the same first-order model as the table above. The response "
              "column is a step the current limit does not reach: "
              "at %.0f:1 the loop overshoots %.0f%% and the error changes sign %d times, at %.0f:1 it "
              "does not overshoot at all." % (
                  worst["ratio"], worst["overshoot_pct"], worst["zero_crossings"],
                  max(r["ratio"] for r in rows)))
        return rep
    if args.noise_sweep:
        rep = cascade.noise_sweep(mo, current_bandwidth_hz=args.current_bandwidth)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(cascade.noise_markdown(rep))
        return rep
    if args.current_delay_sweep:
        rep = cascade.current_delay_sweep(mo, current_bandwidth_hz=args.current_bandwidth)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(cascade.current_delay_markdown(rep))
        return rep
    if args.delay_sweep:
        rep = cascade.speed_delay_sweep(mo, delay_ms=args.delay_ms,
                                        current_bandwidth_hz=args.current_bandwidth)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(cascade.speed_delay_markdown(rep))
        return rep
    rep = cascade.report(mo, args.motor, current_bandwidth_hz=args.current_bandwidth,
                         ratios=tuple(args.ratios))
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(cascade.to_markdown(rep))
    rows = rep["rows"]
    fast = [r for r in rows if r["ratio"] <= 2.0]
    slow = [r for r in rows if r["ratio"] >= 10.0]
    print("")
    print("Closer to the inner loop costs phase margin and buys load rejection: the margin falls from "
          "%.0f deg at 10:1 to %.0f deg at 2:1, and the dip from the same load step falls from %.1f%% "
          "to %.1f%%." % (
              max(r["phase_margin_deg"] for r in slow if r["phase_margin_deg"] is not None),
              min(r["phase_margin_deg"] for r in fast if r["phase_margin_deg"] is not None),
              max(r["load_dip_pct"] for r in slow if r["load_dip_pct"] is not None),
              min(r["load_dip_pct"] for r in fast if r["load_dip_pct"] is not None)))
    print("The current limit is on the reference, not on the current: every ratio peaks at %.1f A "
          "against a %.0f A reference limit." % (rows[0]["peak_current_a"], args.imax))
    return rep


def cmd_autotune(args):
    """Fit R and L from a recorded voltage step, then design the loop from the fit."""
    if getattr(args, "bus_error_sweep", False):
        rep = autotune.bus_error_sweep(motor_mod.get(args.motors[0]), seeds=args.seeds)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(autotune.bus_error_markdown(rep))
        return rep
    if getattr(args, "sat_fit", False):
        rows = autotune.saturation_rows(motor_mod.get(args.motors[0]))
        if args.json:
            print(json.dumps(rows, indent=1))
            return rows
        print(autotune.saturation_markdown(rows))
        return rows
    if args.we_hz:
        rows = []
        for name in args.motors:
            mo = motor_mod.get(name)
            for hz in args.we_hz:
                rec = autotune.record_step(mo, noise_a=args.noise[0], we_rad_s=hz * 2.0 * math.pi)
                fit = autotune.fit_step(rec)
                coupled = autotune.fit_step_coupled(rec, mo["ke"])
                rows.append({"motor": name, "we_hz": hz,
                             "recording_we_hz": rec["we_rad_s"] / (2.0 * math.pi),
                             "R_ohm": None if fit is None else fit["R_ohm"],
                             "L_uh": None if fit is None else fit["L_h"] * 1e6,
                             "fit": fit is not None,
                             "R_coupled_ohm": coupled["R_ohm"],
                             "L_coupled_uh": coupled["L_h"] * 1e6,
                             "coupled_rms_a": coupled["rms_a"]})
        if args.json:
            print(json.dumps(rows, indent=1))
            return rows
        print("%-12s %8s   %-24s %s" % ("motor", "we (Hz)", "first-order fit", "coupled fit"))
        for r in rows:
            first = ("no usable rise" if not r["fit"]
                     else "R %.4f, L %.1f uH" % (r["R_ohm"], r["L_uh"]))
            print("%-12s %8.0f   %-24s R %.4f, L %.1f uH" % (
                r["motor"], r["we_hz"], first, r["R_coupled_ohm"], r["L_coupled_uh"]))
        print("")
        print("A step taken while the machine is turning is not a standstill step: the d axis fills "
              "while the q current rises, so the first-order fit has nothing to fit and refuses. "
              "The coupled fit integrates both axes with the back-EMF term and recovers R and L "
              "anyway, from the same recording.")
        return rows
    rep = autotune.report(motor_mod.EXAMPLES, names=args.motors, bandwidth_hz=args.bandwidth,
                          noise_levels=tuple(args.noise), seeds=args.seeds)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(autotune.to_markdown(rep))
    rows = [r for block in rep["motors"].values() for r in block["rows"]]
    print("")
    print("The recording is synthetic, made by the same first-order model that is then fitted to it, "
          "so these errors are a floor, not an accuracy claim for a real winding.")
    if rows:
        pp = [r["fixed"]["closed_loop"].get("overshoot_pp") for r in rows]
        pp = [p for p in pp if p is not None]
        if pp:
            print("Loop designed from the fitted parameters, run on the true plant: overshoot moves "
                  "by %.2f to %.2f percentage points against the loop designed from the true ones."
                  % (min(pp), max(pp)))
    return rep


def cmd_sensing(args):
    """What current-sense noise does, and what the filter that hides it costs."""
    mo = motor_mod.get(args.motor)
    if args.ripple_sweep:
        print(sim.ripple_markdown(mo))
        return
    if args.duty_sweep:
        rep = sim.duty_sweep(mo, args.bandwidth, i_ref=args.duty_i_ref, t_end=args.t_end)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(sim.duty_markdown(rep))
        return rep
    if args.noise_sweep:
        rep = sensing.noise_sweep(mo, args.bandwidth)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(sensing.noise_sweep_markdown(rep, args.motor))
        return rep
    if args.feedback_delay_sweep:
        rows = sensing.feedback_delay_table(mo, args.bandwidth)
        print(sensing.feedback_delay_markdown(rows, args.motor, args.bandwidth))
        return
    rep = sensing.report(mo, args.motor, bandwidth_hz=args.bandwidth, noise_a=args.noise,
                         filters=sensing.FILTERS, t_end=args.t_end)
    if args.json:
        print(json.dumps({k: v for k, v in rep.items() if k != "rows"}
                         | {"rows": [{k: v for k, v in r.items() if k != "trace"}
                                     for r in rep["rows"]]}, indent=1))
        return rep
    print(sensing.to_markdown(rep))
    clean = sensing.one(mo, args.bandwidth, None, noise_a=0.0, t_end=args.t_end)
    print("")
    print("With a clean measurement the same design ripples %.3f A, so all of the ripple above is "
          "the sensor, not the loop." % clean["ripple_a"])
    print("The noise level is assumed (%.2f A rms), not measured. Filtering buys ripple and pays "
          "margin: read the two columns together, not the ripple alone." % args.noise)
    return rep


def cmd_switching(args):
    """The switching cycle: the duty, the dead time, and the current crossing zero."""
    mo = motor_mod.get(args.motor)
    rep = switching.report(mo, args.bandwidth, fsw=args.fsw, dead_time_s=args.dead_time,
                           substeps=args.substeps, t_end=args.t_end)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(switching.to_markdown(rep))
    return rep


def cmd_losses(args):
    """What the bridge costs: conduction against switching, and the frequency where they cross."""
    rep = losses.report(args.motor, args.current, args.dead_time)
    if args.out:
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, "losses.json"), "w") as fh:
            json.dump(rep, fh, indent=1)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(losses.to_markdown(rep["rows"]))
    print("")
    print(losses.crossover_markdown(rep["current_sweep"]))
    print("")
    print(losses.temperature_markdown(rep["temperature"]))
    print()
    print(losses.bridge_thermal_markdown(rep["bridge_thermal"]))
    if getattr(args, "rr", False):
        print("")
        print(losses.rr_markdown(losses.rr_sweep(args.motor, args.current)))
    if getattr(args, "coss", False):
        print("")
        print(losses.coss_markdown(losses.coss_sweep(motor_mod.get(args.motor))))
    print("")
    at20 = next(r for r in rep["rows"] if abs(r["fsw_hz"] - 20000.0) < 1.0)
    print(textwrap.fill(
        "On the %s at %.1f A rms the bridge loses %.2f W at 20 kHz, %.0f%% of it conduction, and the "
        "crossing where switching takes over is %.0f kHz. Conduction goes as the current squared and "
        "switching as the current, so the crossing moves with load: at 1 A the same bridge is already "
        "switching-dominated at 20 kHz. The whole drive is %.1f%% efficient there, against %.1f%% for "
        "the motor's own copper."
        % (args.motor, args.current, at20["p_inverter_w"],
           100.0 * at20["p_conduction_w"] / at20["p_inverter_w"], rep["crossover_hz"] / 1000.0,
           100.0 * at20["efficiency"], 100.0 * at20["p_out_w"] / (at20["p_out_w"] + at20["p_copper_w"])),
        width=92))
    return rep


def cmd_bus(args):
    """Whether the bus has the volts the design assumed, per motor and then measured."""
    rows = []
    for name in sorted(motor_mod.EXAMPLES):
        mo = motor_mod.get(name)
        need = sim.headroom_requirement(mo, args.bandwidth, args.current)
        need.update({"motor": mo["label"], "bus_v": mo["vdc_v"],
                     "bandwidth_hz": args.bandwidth, "i_ref": args.current})
        rows.append(need)
    mo = motor_mod.get(args.motor)
    rep = sim.bus_sweep(mo, args.bandwidth, i_ref=args.current, wm=args.speed_rpm * 2 * 3.141592653589793 / 60.0,
                        t_end=args.t_end)
    if args.json:
        print(json.dumps({"requirements": rows, "sweep": rep}, indent=1))
        return rep
    print(sim.requirement_markdown(rows))
    print("")
    print(sim.bus_markdown(rep))
    return rep


def build_parser():
    """The CLI's parser, on its own so a test can check the commands the README documents."""
    p = argparse.ArgumentParser(prog="focsim")
    sub = p.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("design", help="print the loop design table")
    d.add_argument("--rate-sweep", action="store_true",
                   help="what the control rate costs: highest bandwidth under the overshoot limit")
    d.add_argument("--rates", type=float, nargs="+", default=list(RATE_SWEEP_HZ),
                   help="control rates to walk, Hz")
    d.add_argument("--rate-motor", default="2207-drone", choices=sorted(motor_mod.EXAMPLES))
    d.add_argument("--rate-top", type=float, default=1500.0)
    d.add_argument("--rate-step-hz", type=float, default=50.0,
                   help="bandwidth grid, Hz (the design table uses 50)")
    d.add_argument("--json", action="store_true")
    d.set_defaults(func=cmd_design)
    r = sub.add_parser("report", help="write the result files")
    r.add_argument("--out", default="results")
    r.set_defaults(func=cmd_report)

    c = sub.add_parser("coupling", help="measure what the missing d axis would do")
    c.add_argument("--speed", action="store_true",
                   help="run the whole speed cascade three ways instead of the current loop")
    c.add_argument("--limit", type=float, default=4.0, help="current limit, A (with --speed)")
    c.add_argument("--d-ref", type=float, nargs="+", default=None, metavar="A",
                   help="ask the decoupled d-axis PI for this current (several allowed) instead "
                        "of zero, and report what it holds and how much speed it buys")
    c.add_argument("--sweep-limits", action="store_true",
                   help="sweep the current limit instead of one operating point")
    c.add_argument("--load", type=float, default=0.020, help="load torque step, N m (with --speed)")
    c.add_argument("--json", action="store_true")
    c.add_argument("--motor", default="2207-drone", choices=sorted(motor_mod.EXAMPLES))
    c.add_argument("--bandwidth", type=float, default=1000.0)
    c.add_argument("--current", type=float, default=5.0)
    c.set_defaults(func=cmd_coupling)

    c.add_argument("--clamp-effect", action="store_true",
                   help="what the two voltage-clamp conventions are worth: per-axis and the vector")
    fw = sub.add_parser("fieldweakening", help="speed a negative d-axis current buys")
    fw.add_argument("--motor", default="5065-hub", choices=sorted(motor_mod.EXAMPLES))
    fw.add_argument("--current", type=float, default=5.0, help="iq held, A")
    fw.add_argument("--imax", type=float, default=fieldweakening.IMAX_A,
                    help="peak current available, A")
    fw.add_argument("--i-sat", type=float, default=None,
                    help="current at which the inductance has halved, A (default: constant L)")
    fw.add_argument("--sim-hold", action="store_true",
                    help="hand the solver's field-weakening point to a controller instead of "
                         "believing the equations: the id the drive needs, the error the loop leaves, "
                         "and the highest speed it still holds")
    fw.add_argument("--bandwidth", type=float, default=1000.0,
                    help="current-loop bandwidth for --sim-hold, Hz")
    fw.add_argument("--sat-sweep", action="store_true",
                    help="the same question at several saturation knees, against constant L")
    fw.add_argument("--json", action="store_true")
    fw.set_defaults(func=cmd_fieldweakening)

    se = sub.add_parser("sensing", help="current-sense noise and the cost of filtering it")
    se.add_argument("--motor", default="2207-drone", choices=sorted(motor_mod.EXAMPLES))
    se.add_argument("--bandwidth", type=float, default=700.0)
    se.add_argument("--noise", type=float, default=sensing.NOISE_A, help="rms sense noise, A")
    se.add_argument("--noise-sweep", action="store_true",
                    help="sweep the assumed noise level instead of fixing it at one value")
    se.add_argument("--feedback-delay-sweep", action="store_true",
                    help="measure a late current measurement instead of the noise/filter trade")
    se.add_argument("--duty-sweep", action="store_true",
                    help="measure a finite duty resolution instead of sense noise")
    se.add_argument("--ripple-sweep", action="store_true",
                    help="the current ripple inside one switching period, which the average-value "
                         "model leaves out")
    se.add_argument("--duty-i-ref", type=float, default=5.0,
                    help="current to hold during --duty-sweep, A")
    se.add_argument("--t-end", type=float, default=0.006)
    se.add_argument("--json", action="store_true")
    se.set_defaults(func=cmd_sensing)

    ad = sub.add_parser("adapt", help="what a gain schedule buys when the bus sags, and what it "
                                      "cannot")
    ad.add_argument("--motor", default="servo-small", choices=sorted(motor_mod.EXAMPLES))
    ad.add_argument("--bandwidth", type=float, default=700.0)
    ad.add_argument("--buses", type=float, nargs="+", default=list(adapt.BUSES))
    ad.add_argument("--current", type=float, default=5.0)
    ad.add_argument("--ke-alpha", type=float, default=None,
                    help="magnet coefficient per K; 0 isolates the resistance")
    ad.add_argument("--speed-rpm", type=float, default=0.0,
                    help="mechanical speed for the hot sweep, rpm: at standstill the magnets' effect "
                         "is invisible because ke*wm is zero")
    ad.add_argument("--hot", action="store_true",
                    help="the same loop on a winding that is hotter, where R has moved")
    ad.add_argument("--temps", type=float, nargs="+", default=list(adapt.TEMPS),
                    help="winding temperatures to report, C")

    wd = sub.add_parser("winding", help="how long a current can be held before the winding is hot")
    wd.add_argument("--motor", default="servo-small", choices=sorted(motor_mod.EXAMPLES))
    wd.add_argument("--currents", type=float, nargs="+", default=[2.0, 5.0, 10.0, 20.0, 30.0])
    wd.add_argument("--limit", type=float, default=winding.CLASS_LIMITS["B"],
                    help="winding temperature to stop at, C: 130 is class B")
    wd.add_argument("--ambient", type=float, default=winding.AMBIENT_C)
    wd.add_argument("--bandwidth", type=float, default=700.0)
    wd.add_argument("--speed-rpm", type=float, default=0.0)
    wd.add_argument("--results", default="results")
    wd.add_argument("--json", action="store_true")
    wd.set_defaults(func=cmd_winding)

    te = sub.add_parser("thermal-estimate",
                        help="the winding temperature from the drive's own voltage and current")
    te.add_argument("--motor", default="5065-hub", choices=sorted(motor_mod.EXAMPLES))
    te.add_argument("--noise", type=float, default=0.02, help="current-sense noise, A")
    te.add_argument("--bridge-ohm", type=float, default=0.005,
                    help="a series resistance the drive does not model, ohm")
    te.add_argument("--json", action="store_true")
    te.set_defaults(func=cmd_thermal_estimate)

    hd = sub.add_parser("headroom",
                        help="the hold time an estimated winding temperature grants, and what its "
                             "own error costs")
    hd.add_argument("--motor", default="servo-small", choices=sorted(motor_mod.EXAMPLES))
    hd.add_argument("--currents", type=float, nargs="+", default=[5.0, 8.0, 12.0])
    hd.add_argument("--start", type=float, default=40.0, help="true winding temperature, C")
    hd.add_argument("--bias", type=float, nargs="+", default=[0.0, -5.1, 5.1],
                    help="estimate bias to price, K")
    hd.add_argument("--json", action="store_true")
    hd.set_defaults(func=cmd_headroom)

    ip = sub.add_parser("interpolate",
                        help="an encoder that timestamps its edges, against the plain difference")
    ip.add_argument("--counts", type=int, nargs="+", default=[4096],
                    help="counts per revolution of the encoder being interpolated")
    ip.add_argument("--speeds", type=float, nargs="+", default=list(encoder.INTERPOLATION_SPEEDS),
                    help="speeds to read the floor at, rad/s")
    ip.add_argument("--clock", type=float, default=encoder.CLOCK_HZ,
                    help="the capture timer's clock, Hz")
    ip.add_argument("--periods", type=float, nargs="+", default=list(encoder.PERIODS),
                    help="sample periods the differenced floor is computed at, s")
    ip.add_argument("--json", action="store_true")
    ip.set_defaults(func=cmd_interpolate)
    en = sub.add_parser("encoder", help="what an encoder's resolution costs the speed estimate")
    en.add_argument("--motor", default="servo-small", choices=sorted(motor_mod.EXAMPLES))
    en.add_argument("--counts", type=int, nargs="+", default=list(encoder.COUNTS))
    en.add_argument("--periods", type=float, nargs="+", default=list(encoder.PERIODS),
                    help="speed-loop sample periods, s")
    en.add_argument("--ripple", type=float, default=encoder.RIPPLE_FRACTION,
                    help="torque ripple budget as a fraction of rated torque")
    en.add_argument("--bandwidth", type=float, default=100.0,
                    help="speed loop bandwidth the ripple is judged against, Hz")
    en.add_argument("--json", action="store_true")
    en.set_defaults(func=cmd_encoder)

    sat = sub.add_parser("saturation",
                         help="the loop a fixed tuning becomes when the winding saturates")
    sat.add_argument("--motor", default="5065-hub", choices=sorted(motor_mod.EXAMPLES))
    sat.add_argument("--bandwidth", type=float, default=700.0, help="the loop's design bandwidth, Hz")
    sat.add_argument("--currents", type=float, nargs="+", default=[0.0, 5.0, 10.0, 20.0, 40.0],
                     help="currents to evaluate the loop at, A")
    sat.add_argument("--i-sat", type=float, default=20.0,
                     help="the current at which L has fallen to half, A")
    sat.add_argument("--json", action="store_true")
    sat.set_defaults(func=cmd_saturation)

    sa2 = sub.add_parser("saturated",
                         help="the same current step with the winding's saturation inside the plant")
    sa2.add_argument("--motor", default="5065-hub", choices=sorted(motor_mod.EXAMPLES))
    sa2.add_argument("--bandwidth", type=float, default=700.0, help="the loop's design bandwidth, Hz")
    sa2.add_argument("--t-end", type=float, default=0.01, help="simulated time, s")
    sa2.add_argument("--json", action="store_true")
    sa2.set_defaults(func=cmd_saturated)

    fl = sub.add_parser("floor", help="a floor under the saturated inductance, and gains designed where the plant is")
    fl.add_argument("--motor", default="5065-hub", choices=sorted(motor_mod.EXAMPLES))
    fl.add_argument("--bandwidth", type=float, default=700.0, help="the loop's design bandwidth, Hz")
    fl.add_argument("--i-ref", type=float, default=15.0, help="the step's reference, A")
    fl.add_argument("--knee", type=float, default=20.0, help="the winding's saturation knee, A")
    fl.add_argument("--t-end", type=float, default=0.01, help="simulated time, s")
    fl.add_argument("--json", action="store_true")
    fl.set_defaults(func=cmd_floor)

    ob = sub.add_parser("observer", help="a tracking observer against the differenced speed estimate")
    ob.add_argument("--bandwidths", type=float, nargs="+", default=[20.0, 50.0, 100.0, 200.0])
    ob.set_defaults(func=cmd_observer)
    ad.add_argument("--t-end", type=float, default=0.006)
    ad.add_argument("--json", action="store_true")
    ad.set_defaults(func=cmd_adapt)

    ca = sub.add_parser("cascade", help="what the speed/current bandwidth ratio costs")
    ca.add_argument("--motor", default="2207-drone", choices=sorted(motor_mod.EXAMPLES))
    ca.add_argument("--current-bandwidth", type=float, default=1000.0)
    ca.add_argument("--ratios", type=float, nargs="+", default=list(cascade.RATIOS))
    ca.add_argument("--delay-sweep", action="store_true",
                    help="sweep the speed-measurement delay against the speed bandwidth instead")
    ca.add_argument("--delay-ms", type=float, default=2.0,
                    help="speed-measurement delay for --delay-sweep, ms")
    ca.add_argument("--current-delay-sweep", action="store_true",
                    help="sweep a stale current measurement against the cascade instead")
    ca.add_argument("--noise-sweep", action="store_true",
                    help="sweep sense noise and the feedback filter against the cascade instead")
    ca.add_argument("--imax", type=float, default=10.0, help="reference current limit, A")
    ca.add_argument("--small-step", action="store_true",
                    help="the inner loop as it is clocked, and a step the current limit never reaches")
    ca.add_argument("--json", action="store_true")
    ca.set_defaults(func=cmd_cascade)

    at = sub.add_parser("autotune", help="identify R and L from a recorded current step")
    at.add_argument("--motors", nargs="+", default=sorted(motor_mod.EXAMPLES),
                    choices=sorted(motor_mod.EXAMPLES))
    at.add_argument("--bandwidth", type=float, default=800.0, help="design bandwidth, Hz")
    at.add_argument("--noise", type=float, nargs="+",
                    default=[0.0, 0.02, autotune.NOISE_A, 0.1], help="rms sense noise levels, A")
    at.add_argument("--seeds", type=int, default=10)
    at.add_argument("--we-hz", type=float, nargs="+",
                    help="fit one recorded step per motor at these electrical frequencies, Hz, "
                         "instead of the full report; 0 is standstill")
    at.add_argument("--bus-error-sweep", action="store_true",
                    help="measure what a wrong bus voltage does to the R and L the fit reads back")
    at.add_argument("--sat-fit", action="store_true",
                    help="fit a recording made on a saturating winding: what the R and L come back as")
    at.add_argument("--json", action="store_true")
    at.set_defaults(func=cmd_autotune)

    sw = sub.add_parser("switching", help="the duty cycle itself, the dead time in it, and small currents")
    sw.add_argument("--motor", default="servo-small", choices=sorted(motor_mod.EXAMPLES))
    sw.add_argument("--bandwidth", type=float, default=700.0, help="design bandwidth, Hz")
    sw.add_argument("--fsw", type=float, default=20000.0, help="switching frequency, Hz")
    sw.add_argument("--dead-time", type=float, default=1e-6, help="dead time per edge, s")
    sw.add_argument("--substeps", type=int, default=200, help="integration steps per switching period")
    sw.add_argument("--t-end", type=float, default=0.006)
    sw.add_argument("--json", action="store_true")
    sw.set_defaults(func=cmd_switching)

    lo = sub.add_parser("losses", help="conduction against switching, and where they cross")
    lo.add_argument("--motor", default="5065-hub")
    lo.add_argument("--current", type=float, default=5.0)
    lo.add_argument("--dead-time", type=float, default=0.5e-6)
    lo.add_argument("--rr", action="store_true",
                    help="add the reverse-recovery table: what the body diode's stored charge costs "
                         "against dead time, which is the thing that creates it")
    lo.add_argument("--coss", action="store_true",
                    help="add the switches' output-capacitance table: the loss with no current in it")
    lo.add_argument("--out", default="results")
    lo.add_argument("--json", action="store_true")
    lo.set_defaults(func=cmd_losses)

    bu = sub.add_parser("bus", help="whether the bus has the volts the loop design assumed")
    bu.add_argument("--motor", default="servo-small", choices=sorted(motor_mod.EXAMPLES))
    bu.add_argument("--bandwidth", type=float, default=700.0, help="design bandwidth, Hz")
    bu.add_argument("--current", type=float, default=5.0, help="step amplitude, A")
    bu.add_argument("--speed-rpm", type=float, default=0.0,
                    help="mechanical speed, rpm, so the back-EMF takes its share of the bus")
    bu.add_argument("--t-end", type=float, default=0.006)
    bu.add_argument("--json", action="store_true")
    bu.set_defaults(func=cmd_bus)

    t = sub.add_parser("tune", help="design the current loop for a motor you describe")
    t.add_argument("--resistance-mohm", type=float, required=True, help="phase resistance, mOhm")
    t.add_argument("--inductance-uh", type=float, required=True, help="phase inductance, uH")
    t.add_argument("--ke", type=float, required=True, help="V per mechanical rad/s, = kt in N*m/A")
    t.add_argument("--inertia", type=float, required=True, help="rotor inertia, kg m^2")
    t.add_argument("--vdc", type=float, required=True, help="DC bus, V")
    t.add_argument("--friction", type=float, default=1e-6, help="viscous friction, N*m*s")
    t.add_argument("--pole-pairs", type=int, default=7)
    t.add_argument("--label", default="your motor")
    t.add_argument("--overshoot", type=float, default=OVERSHOOT_TARGET_PCT,
                   help="overshoot target, percent (default 10)")
    t.add_argument("--current", type=float, default=5.0, help="step amplitude, A")
    t.add_argument("--max-bandwidth", type=float, default=2500.0)
    t.add_argument("--step-hz", type=float, default=50.0)
    t.add_argument("--json", action="store_true")
    t.set_defaults(func=cmd_tune)
    return p


def cmd_thermal_estimate(args):
    """The winding's temperature from the drive's own voltage and current, and what biases it."""
    mo = motor_mod.get(args.motor)
    clean = thermal_estimate.estimate_table(mo, noise_a=args.noise)
    dirty = thermal_estimate.estimate_table(mo, noise_a=args.noise, bridge_ohm=args.bridge_ohm)
    noise = thermal_estimate.noise_table(mo)
    if args.json:
        print(json.dumps({"clean": clean, "bridge": dirty, "noise": noise}, indent=1))
        return
    print("no unmodelled resistance")
    print(thermal_estimate.estimate_markdown(clean))
    print("")
    print("with %.1f mOhm of bridge resistance the drive does not model" % (1000 * args.bridge_ohm))
    print(thermal_estimate.estimate_markdown(dirty))
    print("")
    print(thermal_estimate.noise_markdown(noise))


def cmd_headroom(args):
    """The hold time the winding's estimated temperature grants, against the one it has."""
    mo = motor_mod.get(args.motor)
    rep = thermal_estimate.headroom_table(mo, currents=tuple(args.currents),
                                          t_true_c=args.start, biases_k=tuple(args.bias))
    if args.json:
        print(json.dumps(rep, indent=1))
        return
    print("continuous current at the rating: %.3f A" % rep["continuous_a"])
    print(thermal_estimate.headroom_markdown(rep))


def cmd_winding(args):
    """How long a current can be held before the winding reaches its insulation limit."""
    mo = motor_mod.get(args.motor)
    wm = args.speed_rpm * 2.0 * math.pi / 60.0
    rep = winding.duty(mo, tuple(args.currents), args.limit, ambient_c=args.ambient,
                       bandwidth_hz=args.bandwidth, wm=wm)
    rep["motor"] = args.motor
    path = os.path.join(args.results, "winding.json")
    os.makedirs(args.results, exist_ok=True)
    saved = {}
    if os.path.exists(path):
        with open(path) as fh:
            saved = json.load(fh)
    saved[args.motor] = rep
    with open(path, "w") as fh:
        json.dump(saved, fh, indent=1)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print("%s, ambient %.0f C, limit %.0f C, design %.0f Hz" % (
        mo["label"], args.ambient, args.limit, args.bandwidth))
    print(winding.to_markdown(rep, args.motor))
    print("")
    print("Heat is i^2 R(T) into one thermal resistance and capacity, with copper's own coefficient on "
          "R; both thermal parameters are assumed, not measured, and there is no airflow, no iron loss "
          "and no hot spot inside the slot. The bandwidth column is the same design rule the rest of "
          "this package uses, evaluated on the winding at its limit.")
    return rep


def cmd_encoder(args):
    """What an encoder's own resolution costs the speed the outer loop reads."""
    mo = motor_mod.get(args.motor)
    rows = encoder.table(mo, counts=tuple(args.counts), periods=tuple(args.periods),
                         ripple_fraction=args.ripple, design_hz=args.bandwidth)
    if args.json:
        print(json.dumps(rows, indent=1))
        return rows
    print("%s, speed loop designed at %.0f Hz, torque ripple budget %.0f%% of rated"
          % (mo["label"], args.bandwidth, 100.0 * args.ripple))
    print(encoder.to_markdown(rows))
    print("")
    worst, best = rows[0], rows[-1]
    print("A speed estimate from a difference of two quantised positions has a floor of "
          "2 pi / (counts * period * sqrt(6)), independent of speed, so it is the low-speed end "
          "that suffers: at %.0f counts and %.0f ms the floor is %.2f rad/s, which is %.0f%% of a "
          "10 rad/s command, and the %.0f Hz design's own Kp turns it into %.1f times the rated "
          "torque of ripple. The best row here, %.0f counts at %.0f ms, still leaves %.1f times. "
          "Nothing in this package models any of this: the position is exact before the sensing "
          "noise is added, which is why this section exists."
          % (worst["counts_per_rev"], 1000.0 * worst["period_s"], worst["sigma_w"],
             100.0 * worst["sigma_w"] / 10.0, args.bandwidth, worst["ripple_ratio"],
             best["counts_per_rev"], 1000.0 * best["period_s"], best["ripple_ratio"]))
    return rows


def cmd_interpolate(args):
    """Interpolation: what measuring the time between edges buys, and where it stops buying it."""
    from . import encoder
    rep = encoder.interpolation_rows(counts_per_rev=args.counts[0], speeds=tuple(args.speeds),
                                     clock_hz=args.clock, periods=tuple(args.periods))
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(encoder.interpolation_markdown(rep))
    return rep


def cmd_saturation(args):
    """What the same tuning becomes once the winding saturates: a loop that was never designed."""
    from . import loops
    m = motor_mod.get(args.motor)
    rows = loops.saturation_rows(m, bandwidth_hz=args.bandwidth, currents=tuple(args.currents),
                                 i_sat_a=args.i_sat, delay_s=DELAY_SAMPLES / FSW_HZ)
    if args.json:
        print(json.dumps(rows, indent=1))
        return rows
    print(loops.saturation_markdown(rows, bandwidth_hz=args.bandwidth, i_sat_a=args.i_sat))
    return rows


def cmd_saturated(args):
    m = motor_mod.get(args.motor)
    rows = sim.saturated_step_rows(m, args.bandwidth, t_end=args.t_end)
    if args.json:
        print(json.dumps(rows, indent=2))
    else:
        print(sim.saturated_step_markdown(rows, args.bandwidth))


def cmd_floor(args):
    m = motor_mod.get(args.motor)
    rows = sim.floor_step_rows(m, args.bandwidth, i_ref=args.i_ref, i_knee_a=args.knee,
                               t_end=args.t_end)
    if args.json:
        print(json.dumps(rows, indent=2))
    else:
        print(sim.floor_step_markdown(rows, i_ref=args.i_ref, i_knee_a=args.knee))


def cmd_observer(args):
    """A tracking observer against the differenced speed estimate."""
    from . import encoder
    rep = encoder.observer_sweep(bandwidths_hz=tuple(args.bandwidths))
    print(encoder.observer_markdown(rep))
    return rep


def main(argv=None):
    p = build_parser()
    args = p.parse_args(argv)
    args.func(args)
    return 0


if __name__ == "__main__":
    main()
