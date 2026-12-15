"""Rebuild every README figure from the committed result files.

    results/design.json      loop design, margins, step metrics per motor
    results/sweep.json       bandwidth sweep on one motor
    results/windup.json      step into the voltage limit, with and without anti-windup
    results/speed_step.json  speed step and load rejection

Outputs:

    results/current_loop.png     loop gain with and without delay, and the step responses
    results/bandwidth_sweep.png  where the loop stops being well behaved
    results/windup.png           the integrator, the voltage limit, and what anti-windup buys
    results/speed_loop.png       speed step and load rejection

Run: python3 tools/make_figures.py
"""
import cmath
import json
import math

import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from focsim import fieldweakening as fw  # noqa: E402  (needs ROOT on the path first)

INK = "#0d1117"
SLATE = "#57606a"
GRID = "#e6eaee"
TEAL = "#0b7285"
ACCENT = "#e8590c"
GREEN = "#2f7d4f"
VIOLET = "#7048e8"

plt.rcParams.update({
    "figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white",
    "font.family": "DejaVu Sans", "font.size": 10.5,
    "axes.edgecolor": "#b6bfc9", "axes.labelcolor": INK, "axes.titlecolor": INK,
    "xtick.color": SLATE, "ytick.color": SLATE,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
})

DESIGN = json.load(open(os.path.join(ROOT, "results", "design.json")))
SWEEP = json.load(open(os.path.join(ROOT, "results", "sweep.json")))
WIND = json.load(open(os.path.join(ROOT, "results", "windup.json")))
SPEED = json.load(open(os.path.join(ROOT, "results", "speed_step.json")))
SENSING = json.load(open(os.path.join(ROOT, "results", "sensing.json")))
AUTOTUNE = json.load(open(os.path.join(ROOT, "results", "autotune.json")))
MOTORS = {m["name"]: m for m in DESIGN["motors"]}


def loop_gain(R, L, Kp, Ki, f, delay_s):
    s = 2j * math.pi * f
    g = (Kp + Ki / s) / (L * s + R)
    return g * cmath.exp(-s * delay_s) if delay_s else g


def fig_current_loop():
    d = MOTORS["2207-drone"]["current_loop"]
    m = MOTORS["2207-drone"]["motor"]
    R, L = m["R_ohm"], m["L_uh"] * 1e-6
    Kp, Ki = d["Kp_v_per_a"], d["Ki_v_per_a_s"]
    delay = d["delay_s"]

    freqs = np.logspace(1, 4.3, 900)
    mag = [20 * math.log10(abs(loop_gain(R, L, Kp, Ki, f, delay))) for f in freqs]
    mag0 = [20 * math.log10(abs(loop_gain(R, L, Kp, Ki, f, 0.0))) for f in freqs]
    ph, ph0, shift, last = [], [], 0.0, None
    for f in freqs:
        g = loop_gain(R, L, Kp, Ki, f, delay)
        raw = math.degrees(cmath.phase(g))
        if last is not None:
            if raw - last < -180:
                shift += 360.0
            elif raw - last > 180:
                shift -= 360.0
        last = raw
        ph.append(raw + shift)
    ph0 = []
    for f in freqs:
        g = loop_gain(R, L, Kp, Ki, f, 0.0)
        ph0.append(math.degrees(cmath.phase(g)))

    fig = plt.figure(figsize=(13.4, 6.0), dpi=170)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.05, 1], hspace=0.12, wspace=0.22)
    ax1 = fig.add_subplot(gs[0, 0])
    axp = fig.add_subplot(gs[1, 0], sharex=ax1)
    ax2 = fig.add_subplot(gs[:, 1])

    ax1.semilogx(freqs, mag, color=TEAL, lw=2.0, label="with a 2-sample delay")
    ax1.semilogx(freqs, mag0, color=TEAL, lw=1.1, ls="--", alpha=0.6, label="ideal, no delay")
    ax1.axhline(0, color=SLATE, lw=0.9)
    ax1.axvline(d["crossover_hz"], color=SLATE, lw=0.9, ls=":")
    ax1.set_ylabel("loop gain (dB)")
    ax1.set_ylim(-45, 50)
    ax1.set_title("Current loop at the 1 kHz design bandwidth", loc="left",
                  fontsize=12, fontweight="bold", pad=8)
    ax1.legend(loc="lower left", frameon=False, fontsize=9)
    ax1.annotate("crossover %.0f Hz" % d["crossover_hz"], xy=(d["crossover_hz"], 0),
                 xytext=(10, 16), textcoords="offset points", fontsize=9, color=INK)
    ax1.tick_params(labelbottom=False)

    axp.semilogx(freqs, ph, color=ACCENT, lw=1.9, label="with delay")
    axp.semilogx(freqs, ph0, color=ACCENT, lw=1.0, ls="--", alpha=0.6, label="ideal")
    axp.axhline(-180, color=SLATE, lw=0.9, ls="--")
    axp.axvline(d["crossover_hz"], color=SLATE, lw=0.9, ls=":")
    axp.set_ylabel("phase (deg)")
    axp.set_xlabel("frequency (Hz)")
    axp.set_ylim(-270, -60)
    axp.text(0.02, 0.06, "phase margin %.0f deg, %.0f deg before the delay"
             % (d["phase_margin_deg"], d["phase_margin_ideal_deg"]),
             transform=axp.transAxes, fontsize=9, color=INK, va="bottom")
    axp.legend(loc="lower left", frameon=False, fontsize=9)

    from focsim import motor as motor_mod, sim
    colors = {"2207-drone": GREEN, "5065-hub": TEAL, "servo-small": ACCENT}
    for name, entry in MOTORS.items():
        mm = motor_mod.get(name)
        run = sim.sim_current_step(mm, entry["current_loop"]["design_bandwidth_hz"], i_ref=5.0,
                                   t_end=0.004, delay_samples=2)
        ax2.plot([p["t"] * 1000 for p in run["trace"]], [p["i"] for p in run["trace"]],
                 color=colors[name], lw=2.0,
                 label="%s, %.0f Hz: %.0f%% overshoot"
                       % (name, entry["current_loop"]["design_bandwidth_hz"],
                          entry["current_loop"]["overshoot_pct"]))
    tt = np.linspace(0, 4, 400)
    tau = 1e3 / (2 * math.pi * 1000.0)
    ax2.plot(tt, 5 * (1 - np.exp(-tt / tau)), color=SLATE, lw=1.1, ls="--",
             label="ideal first order, no delay")
    ax2.axhline(5.0, color=SLATE, lw=0.8, ls=":")
    ax2.set_xlabel("time (ms)")
    ax2.set_ylabel("q-axis current (A)")
    ax2.set_ylim(0, 8)
    ax2.set_title("Step response, simulated at 20 kHz", loc="left",
                  fontsize=12, fontweight="bold", pad=8)
    ax2.legend(loc="lower right", frameon=False, fontsize=8.8)
    out = os.path.join(ROOT, "results", "current_loop.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def fig_sweep():
    pts = SWEEP["points"]
    bw = np.array([p["bandwidth_hz"] for p in pts], dtype=float)
    pm = np.array([p["phase_margin_deg"] if p["phase_margin_deg"] is not None else np.nan for p in pts])
    ov = np.array([p["overshoot_pct"] if p["overshoot_pct"] is not None else np.nan for p in pts])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.4, 5.2), dpi=170)
    ax1.plot(bw, pm, color=TEAL, lw=2.0, marker="o", ms=4)
    ax1.axhline(45, color=ACCENT, lw=1.1, ls="--")
    ax1.text(bw[0] + 20, 47, "45 deg", color=ACCENT, fontsize=9)
    ax1.set_xscale("log")
    ax1.set_xlabel("current-loop bandwidth (Hz, log)")
    ax1.set_ylabel("phase margin (deg)")
    ax1.set_ylim(0, 100)
    ax1.set_title("The delay eats the margin: 54 deg left at 1 kHz, none by 2.5 kHz",
                  loc="left", fontsize=12, fontweight="bold", pad=10)

    ax2.plot(bw, ov, color=ACCENT, lw=2.0, marker="o", ms=4)
    ax2.set_xscale("log")
    ax2.set_yscale("log")
    ax2.axhline(10, color=SLATE, lw=1.1, ls="--")
    ax2.text(bw[0] + 20, 11, "10% overshoot", color=SLATE, fontsize=9)
    best = MOTORS["2207-drone"]["current_loop"]["max_bandwidth_10pct_overshoot"]["bandwidth_hz"]
    if best:
        ax2.axvline(best, color=GREEN, lw=1.2, ls=":")
        ax2.annotate("%.0f Hz: last design under 10%%" % best, xy=(best, 10),
                     xytext=(-10, 46), textcoords="offset points", ha="right",
                     fontsize=9, color=GREEN,
                     arrowprops=dict(arrowstyle="-", color=GREEN, lw=0.8))
    ax2.set_xlabel("current-loop bandwidth (Hz, log)")
    ax2.set_ylabel("simulated overshoot (%, log)")
    ax2.set_title("Same motor, same delay: the overshoot cliff", loc="left",
                  fontsize=12, fontweight="bold", pad=10)
    fig.suptitle("2207 example motor, 5 A step, 20 kHz control rate, two control periods of delay  "
                 "\u00b7  simulated", x=0.006, ha="left", fontsize=10.5, color=SLATE, y=0.995)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out = os.path.join(ROOT, "results", "bandwidth_sweep.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def fig_windup():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.4, 5.0), dpi=170)
    styles = (("none", ACCENT, "-", "no anti-windup"),
              ("conditional", GREEN, "-", "conditional integration"),
              ("backcalc", TEAL, "-", "back-calculation, Tt = Kp/Ki"))
    for key, color, ls, label in styles:
        w = WIND[key]
        tr = w["trace"]
        ax1.plot([p["t"] * 1000 for p in tr], [p["i"] for p in tr], color=color, lw=2.0, ls=ls,
                 label="%s: %.0f%% overshoot, %.2f ms" % (label, w["overshoot_pct"] or 0.0,
                                                          (w["settling_s"] or 0.0) * 1000))
        ax2.plot([p["t"] * 1000 for p in tr], [p["u"] for p in tr], color=color, lw=1.8, ls=ls,
                 label=label)
    if WIND.get("clamped"):
        cl = WIND["clamped"]
        ax1.plot([p["t"] * 1000 for p in cl["trace"]], [p["i"] for p in cl["trace"]],
                 color=VIOLET, lw=2.0, ls="--",
                 label="back-calculation + a %.0f A current clamp: peak %.1f A, holds %.1f A"
                       % (cl["limit_a"], cl["peak_a"], cl["final_a"]))
        ax1.axhline(cl["limit_a"], color=VIOLET, lw=0.9, ls=":")
        ax1.text(2.6, cl["limit_a"] + 0.6, "%.0f A limit" % cl["limit_a"], fontsize=8.5,
                 color=VIOLET)
        ax2.plot([p["t"] * 1000 for p in cl["trace"]], [p["u"] for p in cl["trace"]],
                 color=VIOLET, lw=1.8, ls="--", label="with a current clamp")
    ax1.axhline(WIND["i_ref"], color=SLATE, lw=0.9, ls=":")
    ax1.text(0.15, WIND["i_ref"] + 0.8, "20 A reference", fontsize=9, color=SLATE)
    ax1.set_xlabel("time (ms)")
    ax1.set_ylabel("q-axis current (A)")
    ax1.set_title("20 A step on a small bus: the controller runs out of volts", loc="left",
                  fontsize=12, fontweight="bold", pad=10)
    ax1.legend(loc="lower right", frameon=False, fontsize=8.6)

    ax2.set_xlabel("time (ms)")
    ax2.set_ylabel("integrator state (A)")
    ax2.set_title("what each strategy does to the integrator", loc="left", fontsize=12,
                  fontweight="bold", pad=10)
    ax2.legend(loc="lower right", frameon=False, fontsize=8.6)
    fig.tight_layout()
    out = os.path.join(ROOT, "results", "windup.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def fig_speed():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.4, 5.0), dpi=170,
                                   gridspec_kw={"width_ratios": [1.25, 1]})
    entry = SPEED["motors"]["2207-drone"]
    tr = entry["trace"]
    t = [p["t"] * 1000 for p in tr]
    ax1.plot(t, [p["w"] for p in tr], color=GREEN, lw=2.2)
    ax1.axhline(SPEED["w_ref"], color=SLATE, lw=0.9, ls=":")
    ax1.axvline(SPEED["load_step_time"] * 1000, color=SLATE, lw=1.0, ls=":")
    ax1.text(SPEED["load_step_time"] * 1000 + 6, 12, "0.02 N m load step", fontsize=9, color=SLATE)
    ax1.set_xlabel("time (ms)")
    ax1.set_ylabel("speed (rad/s)")
    ax1.set_ylim(0, 115)
    ax1.set_title("Speed loop at %.0f Hz: step to 100 rad/s, then a load step"
                  % entry["speed_bandwidth_hz"], loc="left", fontsize=12,
                  fontweight="bold", pad=10)

    ax2.plot(t, [p["i"] for p in tr], color=TEAL, lw=1.9)
    ax2.axhline(10.0, color=ACCENT, lw=1.0, ls="--")
    ax2.text(6, 10.4, "10 A current limit", fontsize=9, color=ACCENT)
    ax2.axvline(SPEED["load_step_time"] * 1000, color=SLATE, lw=1.0, ls=":")
    ax2.set_xlabel("time (ms)")
    ax2.set_ylabel("q-axis current (A)")
    ax2.set_title("Current command during the same run", loc="left", fontsize=12,
                  fontweight="bold", pad=10)
    fig.tight_layout()
    out = os.path.join(ROOT, "results", "speed_loop.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def fig_sensing():
    """What the sense-noise filter buys, against what it costs in phase margin."""
    rows = [r for r in SENSING["rows"]]
    labels = ["none" if r["filter_hz"] is None else "%g" % (r["filter_hz"] / 1000.0) for r in rows]
    ripple = [r["ripple_a"] for r in rows]
    pm = [r["phase_margin_deg"] for r in rows]
    over = [r["overshoot_pct"] for r in rows]
    x = list(range(len(rows)))
    fig, ax = plt.subplots(figsize=(8.4, 3.9))
    ax.plot(x, ripple, "o-", color=TEAL, lw=2.2, label="current ripple (A rms)")
    ax.set_ylabel("current ripple (A rms)", color=TEAL)
    ax.tick_params(axis="y", colors=TEAL)
    ax.set_ylim(0, max(ripple) * 1.35)
    for xi, v in zip(x, ripple):
        ax.annotate("%.3f" % v, (xi, v), textcoords="offset points", xytext=(0, 7),
                    ha="center", color=TEAL, fontsize=8.5)
    ax2 = ax.twinx()
    ax2.plot(x, pm, "s--", color=ACCENT, lw=1.8, label="phase margin (deg)")
    ax2.plot(x, over, "^:", color=GREEN, lw=1.5, label="overshoot (%)")
    ax2.set_ylabel("margin (deg) / overshoot (%)")
    ax2.set_ylim(0, max(max(pm), max(over)) * 1.15)
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_xlabel("current-feedback filter corner (kHz, none on the left)")
    ax.set_title("%s at %.0f Hz, %.2f A of sense noise" % (SENSING["motor"],
                 SENSING["bandwidth_hz"], SENSING["noise_a"]),
                 loc="left", fontsize=12, fontweight="bold", pad=10)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=3,
              fontsize=9, frameon=False)
    fig.tight_layout()
    out = os.path.join(ROOT, "results", "sensing.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def fig_fieldweakening():
    """The current circle and the voltage ellipse: why a negative id buys speed."""
    from focsim import motor as motor_mod
    mo = motor_mod.get("5065-hub")
    iq = 5.0
    imax = 10.0
    base = fw.max_we_without_field_weakening(mo, iq) / (2 * math.pi)
    top = fw.max_we_with_field_weakening(mo, iq, imax) / (2 * math.pi)
    R, L, ke, vmax = mo["R"], mo["L"], mo["ke"], mo["vmax"]

    def ellipse(hz):
        we = 2 * math.pi * hz
        ids, iqs = [], []
        for k in range(241):
            i = -imax + 2 * imax * k / 240.0
            A = R * R + (we * L) ** 2
            B = -2 * R * we * L * i + 2 * we * L * (R * i + ke * we)
            C = (we * L * i) ** 2 + (R * i + ke * we) ** 2 - vmax ** 2
            disc = B * B - 4 * A * C
            if disc < 0:
                continue
            for root in ((-B + math.sqrt(disc)) / (2 * A), (-B - math.sqrt(disc)) / (2 * A)):
                if -imax - 0.5 <= root <= 0.5:
                    ids.append(root); iqs.append(i)
        return ids, iqs

    fig, axes = plt.subplots(1, 2, figsize=(9.8, 4.7), gridspec_kw={"width_ratios": [1.0, 1.0]})
    ax = axes[0]
    t = [2 * math.pi * k / 240 for k in range(241)]
    ax.plot([imax * math.cos(a) for a in t], [imax * math.sin(a) for a in t],
            color=SLATE, lw=1.3, label="current circle (%.0f A)" % imax)
    for hz, colour, name in ((base, TEAL, "voltage limit at base speed %.0f Hz" % base),
                             (top, ACCENT, "voltage limit at %.0f Hz" % top)):
        ids, iqs = ellipse(hz)
        ax.plot(ids, iqs, color=colour, lw=2.0, label=name)
    ax.scatter([0.0], [iq], color=TEAL, zorder=5, s=40)
    id_top = fw.best_id(mo, iq, 2 * math.pi * top, imax)
    ax.scatter([id_top], [iq], color=ACCENT, zorder=5, s=40)
    ax.annotate("id = %+.1f A" % id_top, (id_top, iq), textcoords="offset points",
                xytext=(-8, -16), ha="right", color=ACCENT, fontsize=9)
    ax.set_xlabel("id (A)")
    ax.set_ylabel("iq (A)")
    ax.set_xlim(-imax * 1.05, imax * 1.05)
    ax.set_ylim(-imax * 1.05, imax * 1.05)
    ax.axhline(0.0, color=GRID, lw=0.8)
    ax.axvline(0.0, color=GRID, lw=0.8)
    ax.set_title("the same iq at a higher speed needs id", loc="left", fontsize=11.5,
                 fontweight="bold", pad=10)
    ax.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.20), ncol=1)

    ax = axes[1]
    names, bases, tops = [], [], []
    for name in ("5065-hub", "2207-drone", "servo-small"):
        m2 = motor_mod.get(name)
        b = fw.max_we_without_field_weakening(m2, 5.0) / (2 * math.pi)
        tp = fw.max_we_with_field_weakening(m2, 5.0, 10.0) / (2 * math.pi)
        names.append(name); bases.append(b); tops.append(tp)
    x = np.arange(len(names))
    ax.bar(x - 0.2, bases, width=0.4, color=TEAL, label="base speed")
    ax.bar(x + 0.2, tops, width=0.4, color=ACCENT, label="with field weakening")
    ax.set_ylim(0, max(tops) * 1.18)          # room for the percentage above each bar
    for xi, b, tp in zip(x, bases, tops):
        ax.text(xi + 0.2, tp * 1.02, "%+.1f%%" % (100 * (tp / b - 1)), ha="center", fontsize=8.5,
                color=INK)
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.set_ylabel("electrical speed (Hz)")
    ax.set_title("what 10 A of headroom actually buys", loc="left", fontsize=11.5,
                 fontweight="bold", pad=10)
    ax.legend(fontsize=9, frameon=False)
    fig.tight_layout()
    out = os.path.join(ROOT, "results", "fieldweakening.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


def fig_autotune():
    """One recorded voltage step with both fits, and what sensor noise does to the identified L."""
    from focsim import autotune as at
    from focsim import motor as motor_mod
    mo = motor_mod.get("2207-drone")
    noise = at.NOISE_A
    rec = at.record_step(mo, noise_a=noise, quant_a=at.QUANT_A, seed=0)
    fits = {"free": at.fit_step(rec), "fixed": at.fit_step(rec, delay_samples=2.0)}
    v = rec["v_step_v"]
    ts = [r["t"] * 1e6 for r in rec["rows"]]
    ys = [r["i"] for r in rec["rows"]]
    tsamp = 1e6 / rec["fsw"]
    td = 2.0 * tsamp
    tau_true = mo["L"] / mo["R"]
    t_true = [t for t in ts if t >= td]
    i_true = [v / mo["R"] * (1.0 - math.exp(-(t - td) / (tau_true * 1e6))) for t in t_true]

    fig, axes = plt.subplots(1, 2, figsize=(9.8, 4.7), gridspec_kw={"width_ratios": [1.05, 1.0]})
    ax = axes[0]
    ax.plot(ts, ys, color=SLATE, lw=0.7, alpha=0.55,
            label="recording, %.2f A rms sense noise" % noise)
    ax.plot(t_true, i_true, color=TEAL, lw=2.0, ls="--", label="true plant (R and L as built)")
    for key, colour, style, name in (("fixed", ACCENT, "-", "fit, delay fixed"),
                                     ("free", GREEN, ":", "fit, delay free")):
        f = fits[key]
        t_fit = [t for t in ts if t >= f["delay_samples"] * tsamp]
        i_fit = [f["i_inf_a"] * (1.0 - math.exp(-(t - f["delay_samples"] * tsamp)
                                                 / (f["tau_s"] * 1e6)))
                 + f["i0_a"] * math.exp(-(t - f["delay_samples"] * tsamp) / (f["tau_s"] * 1e6))
                 for t in t_fit]
        ax.plot(t_fit, i_fit, color=colour, lw=1.8, ls=style,
                label="%s: R %.4f ohm, L %.1f uH" % (name, f["R_ohm"], f["L_uh"]))
    ax.set_xlim(0.0, 1500.0)
    ax.set_xlabel("time after the voltage step (us)")
    ax.set_ylabel("current (A)")

    ax.set_title("R from the final value, L from the time constant", loc="left", fontsize=11.5,
                 fontweight="bold", pad=10)
    ax.legend(fontsize=8, frameon=False, loc="lower right")
    ax.text(0.02, 0.96, "true R %.4f ohm, L %.1f uH" % (mo["R"], mo["L"] * 1e6),
            transform=ax.transAxes, fontsize=8.5, color=SLATE, va="top")

    ax = axes[1]
    colours = {"2207-drone": TEAL, "5065-hub": ACCENT, "servo-small": GREEN}
    for name, block in AUTOTUNE["motors"].items():
        noises = [r["noise_a"] for r in block["rows"]]
        free = [r["free"]["L_err_pct_median"] for r in block["rows"]]
        fixed = [r["fixed"]["L_err_pct_median"] for r in block["rows"]]
        ax.plot(noises, free, color=colours[name], lw=1.9, marker="o", ms=5,
                label="%s, delay free" % name)
        ax.plot(noises, fixed, color=colours[name], lw=1.6, ls="--", marker="s", ms=4,
                label="%s, delay fixed" % name)
    ax.set_xlabel("current-sense noise (A rms)")
    ax.set_ylabel("error in the identified L (%)")
    ax.set_title("delay and time constant trade off", loc="left",
                 fontsize=11.5, fontweight="bold", pad=10)
    ax.legend(fontsize=7.6, frameon=False, ncol=2, loc="upper left")
    fig.tight_layout()
    out = os.path.join(ROOT, "results", "autotune.png")
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)


if __name__ == "__main__":
    fig_current_loop()
    fig_sweep()
    fig_windup()
    fig_speed()
    fig_sensing()
    fig_fieldweakening()
    fig_autotune()
