"""What an encoder's own resolution costs the speed the outer loop reads.

The package's sensing model is three knobs - noise, a first-order filter, a transport delay - and all
three are pure: the position is exact before the noise is added. A real encoder reports position in
counts, so the speed is a difference of two rounded numbers, and at low speed that difference is a
handful of counts. This computes the noise floor that quantisation alone puts on the speed estimate,
checks it against a Monte Carlo of the same estimator, and turns it into the gain it allows: a speed
PI multiplies the estimate by Kp, so a torque ripple budget puts a ceiling on Kp and therefore on the
bandwidth the loop can be designed for.

Nothing here is a measurement. The counts per revolution are a parameter, not a datasheet value.
"""
import math
import textwrap

import numpy as np

#: counts per revolution the table uses: an incremental encoder at 1024 and 4096 lines, and a
#: 14-bit absolute encoder, which is 16384 counts
COUNTS = (1024, 4096, 16384)

#: speed-loop sample intervals, s. The cascade runs its outer loop at these rates.
PERIODS = (0.001, 0.005)

#: torque ripple the speed estimate is allowed to inject, as a fraction of the motor's rated torque
RIPPLE_FRACTION = 0.02


def counts_per_rad(counts_per_rev):
    return counts_per_rev / (2.0 * math.pi)


def speed_noise_rad_s(counts_per_rev, period_s, samples=1):
    """Standard deviation of a speed estimate from a difference of quantised positions, rad/s.

    One count is ``2 pi / counts`` of position, and a uniform rounding error has standard deviation
    ``count / sqrt(12)``. A difference of two of them, divided by the time between them, has
    ``sqrt(2)`` of that, so the estimate's own floor is ``2 pi / (counts * period * sqrt(6))`` for a
    one-sample difference, falling as ``1/sqrt(samples)`` when the difference is taken over more
    samples - at the cost of reporting an older speed.
    """
    if counts_per_rev <= 0 or period_s <= 0 or samples < 1:
        raise ValueError("counts, period and samples must be positive")
    one = (2.0 * math.pi / counts_per_rev) / (period_s * math.sqrt(12.0)) * math.sqrt(2.0)
    return one / math.sqrt(float(samples))


def simulate_noise(counts_per_rev, period_s, speed_rad_s, samples=1, trials=4000, seed=0):
    """The same floor from a Monte Carlo of a constant-speed encoder, as a check on the formula."""
    rng = np.random.default_rng(seed)
    count = 2.0 * math.pi / counts_per_rev
    t = period_s * np.arange(trials + samples)
    true = speed_rad_s * t
    quantised = np.round(true / count) * count
    estimate = (quantised[samples:] - quantised[:-samples]) / (samples * period_s)
    return float(np.std(estimate))


def tracking_observer(counts_per_rev, period_s, speed_rad_s, bandwidth_hz, samples=1,
                      trials=2000, seed=0):
    """A model-based speed estimate: a double pole on the position error, instead of a difference.

    The differenced estimate throws away everything the model knows - that the position it is reading
    came from a shaft that has to obey its own dynamics - so it converts quantisation straight into
    speed noise. A tracking observer carries a position and a speed state and corrects both from the
    position error, with both poles at ``bandwidth_hz``:

        e = theta_meas - theta_hat
        theta_hat += (w_hat + 2 w_o e) T
        w_hat     += (w_o^2 e) T

    Its noise falls with the bandwidth and its lag rises, which is the trade the difference estimator
    does not offer at all: this returns both, so the comparison is like for like.
    """
    from . import metrics
    w_o = 2.0 * math.pi * bandwidth_hz
    rng = np.random.default_rng(seed)
    q = 2.0 * math.pi / counts_per_rev
    steps = 200
    noise = []
    lags = []
    for _ in range(trials):
        theta_true = 0.0
        theta_hat = 0.0
        w_hat = speed_rad_s
        est = []
        for _ in range(steps):
            theta_true += speed_rad_s * period_s
            measured = q * math.floor(theta_true / q + rng.random())
            e = measured - theta_hat
            theta_hat += (w_hat + 2.0 * w_o * e) * period_s
            w_hat += (w_o * w_o * e) * period_s
            est.append(w_hat)
        tail = np.asarray(est[len(est) // 2:])
        noise.append(float(tail.std()))
        lags.append(speed_rad_s - float(tail.mean()))
    return {"bandwidth_hz": bandwidth_hz, "counts_per_rev": counts_per_rev,
            "period_s": period_s, "noise_rad_s": float(np.median(noise)),
            "lag_rad_s": float(np.median(lags)),
            "difference_noise_rad_s": speed_noise_rad_s(counts_per_rev, period_s, samples)}


def observer_sweep(counts_per_rev=4096, period_s=1e-3, speed_rad_s=10.0,
                   bandwidths_hz=(20.0, 50.0, 100.0, 200.0)):
    """The observer's noise against its lag, beside the differenced estimate's own floor.

    The bandwidths stop at 200 Hz because the discrete observer has a stability edge just above it:
    with both poles at ``w_o`` the update is stable while ``w_o T`` is small, and by 300 Hz - ``w_o T``
    of 1.9 - the noise has run away and the estimate is useless. That is a property of this
    implementation, not of observers, and it is the first thing to check before using one.
    """
    rows = [tracking_observer(counts_per_rev, period_s, speed_rad_s, bw) for bw in bandwidths_hz]
    return {"rows": rows, "speed_rad_s": speed_rad_s}


def observer_markdown(rep):
    lines = ["| observer bandwidth | speed noise | speed lag | differenced estimate noise |",
             "| ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz | %.3f rad/s | %.4f rad/s | %.2f rad/s |" % (
            r["bandwidth_hz"], r["noise_rad_s"], r["lag_rad_s"], r["difference_noise_rad_s"]))
    return "\n".join(lines)


def bandwidth_for_ripple(motor, counts_per_rev, period_s, ripple_fraction=RIPPLE_FRACTION,
                         samples=1):
    """The speed-loop bandwidth whose estimate noise stays inside a torque-ripple budget, Hz.

    The speed PI's proportional term turns a speed error into a torque command: ``Kp = J ws / kt``.
    With the estimate's own noise ``sigma_w`` on the input, the torque ripple it injects is
    ``Kp sigma_w``, so a budget of ``ripple_fraction`` of the rated torque (``kt`` times the peak
    current) allows ``Kp = ripple * kt i_peak / sigma_w`` and therefore
    ``ws = Kp kt / J``, which is the bandwidth this estimator supports.
    """
    sigma = speed_noise_rad_s(counts_per_rev, period_s, samples)
    i_peak = motor.get("iq_a", motor.get("i_peak_a", 5.0))
    kt = motor["kt"]
    ripple_torque = ripple_fraction * kt * i_peak
    kp_max = ripple_torque / sigma
    ws = kp_max * kt / motor["J"]
    return {"sigma_w": sigma, "kp_max": kp_max, "bandwidth_hz": ws / (2.0 * math.pi),
            "ripple_torque_nm": ripple_torque}


def table(motor, counts=COUNTS, periods=PERIODS, ripple_fraction=RIPPLE_FRACTION,
          speeds=(10.0, 1000.0), design_hz=100.0):
    """One row per encoder and sample period: the estimate's floor and what it does to a design.

    ``counts_per_sample`` at two speeds is what says whether the estimate is dominated by
    quantisation; ``ripple_ratio`` is the torque ripple a loop designed at ``design_hz`` would inject,
    as a multiple of the motor's rated torque, which is the number that decides whether the estimate
    can feed the loop at all.
    """
    kp_design = motor["J"] * 2.0 * math.pi * design_hz / motor["kt"]
    i_peak = motor.get("iq_a", motor.get("i_peak_a", 5.0))
    rated_torque = motor["kt"] * i_peak
    rows = []
    for counts_per_rev in counts:
        for period_s in periods:
            fit = bandwidth_for_ripple(motor, counts_per_rev, period_s, ripple_fraction)
            rows.append({
                "counts_per_rev": counts_per_rev, "period_s": period_s,
                "sigma_w": fit["sigma_w"], "bandwidth_hz": fit["bandwidth_hz"],
                "counts_per_sample_low": counts_per_rev * speeds[0] * period_s / (2.0 * math.pi),
                "counts_per_sample_high": counts_per_rev * speeds[-1] * period_s / (2.0 * math.pi),
                "kp_design": kp_design, "rated_torque_nm": rated_torque,
                "ripple_ratio": kp_design * fit["sigma_w"] / rated_torque,
                "design_hz": design_hz,
            })
    return rows


def to_markdown(rows):
    out = ["| encoder | sample period | speed estimate floor | counts per sample at 10 / 1000 rad/s |"
           " torque ripple of a %.0f Hz design |" % rows[0]["design_hz"],
           "| --- | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %d counts/rev | %.0f ms | %.2f rad/s | %.1f / %.0f | %.1f x rated |" % (
            r["counts_per_rev"], 1000.0 * r["period_s"], r["sigma_w"],
            r["counts_per_sample_low"], r["counts_per_sample_high"], r["ripple_ratio"]))
    return "\n".join(out)


#: the reference clock an interpolating encoder counts, Hz: a microcontroller's capture timer
CLOCK_HZ = 50e6

#: speeds the interpolation table is read at, rad/s - a crawl, a slow servo, a wheel, the crossover
#: and a hub motor
INTERPOLATION_SPEEDS = (1.0, 10.0, 100.0, 343.0, 1000.0)


def edge_period_s(counts_per_rev, speed_rad_s):
    """How long one count lasts at a speed, s: ``2 pi / (counts w)``.

    That is the interval an interpolating encoder has to time, and it is also the rate at which such
    an estimate can be updated at all - the edge rate, which is why interpolation trades a noise floor
    for a latency that grows as the speed falls.
    """
    if counts_per_rev <= 0 or speed_rad_s <= 0:
        raise ValueError("counts and speed are positive")
    return 2.0 * math.pi / (counts_per_rev * speed_rad_s)


def interpolated_noise_rad_s(counts_per_rev, speed_rad_s, clock_hz=CLOCK_HZ):
    """The floor when the *time* between two edges is measured instead of the position counted, rad/s.

    A difference of quantised positions has a floor that does not depend on speed, which is what makes
    it unusable at a crawl. An encoder that timestamps its edges turns the same one count into a time
    - ``dt = 2 pi / (counts w)`` - and measures that with a reference clock, so the relative error is
    ``1 / (f_c dt)`` instead of ``1`` count over the counts in a sample period:

        sigma_w = w^2 counts / (2 pi f_c sqrt(6))

    The ``sqrt(6)`` is the same one the differenced estimate carries - two timestamps, each with a
    uniform half-tick error, differenced - so the two floors differ only in what is being quantised.
    Note the square: the interpolated floor rises with the square of the speed, where the differenced
    one is flat, so interpolation is a low-speed instrument and a high-speed liability.
    """
    if clock_hz <= 0:
        raise ValueError("a clock is positive")
    dt = edge_period_s(counts_per_rev, speed_rad_s)
    ticks = dt * clock_hz
    if ticks < 2.0:
        raise ValueError("the clock cannot resolve one count at this speed")
    return speed_rad_s / (ticks * math.sqrt(6.0))


def simulate_interpolated_noise(counts_per_rev, speed_rad_s, clock_hz=CLOCK_HZ, trials=4000,
                                seed=0):
    """The same floor from a Monte Carlo: two edge timestamps, each rounded to a clock tick."""
    rng = np.random.default_rng(seed)
    dt = edge_period_s(counts_per_rev, speed_rad_s)
    ticks = dt * clock_hz
    measured = (ticks + rng.uniform(-0.5, 0.5, trials) - rng.uniform(-0.5, 0.5, trials)) / clock_hz
    estimate = (2.0 * math.pi / counts_per_rev) / measured
    return float(np.std(estimate))


def interpolation_rows(counts_per_rev=4096, speeds=INTERPOLATION_SPEEDS, clock_hz=CLOCK_HZ,
                       periods=PERIODS):
    """The two floors side by side, and the rate an interpolated estimate can be updated at.

    The Limits say an encoder's interpolation is absent. This is what it buys and what it costs: below
    the speed where the two floors cross, interpolation is better by however many clock ticks fit in
    one count; above it, the plain difference is the better estimator and interpolation is a
    regression. The last column is the price - an interpolated estimate is only as fresh as the last
    edge, so its update rate is the edge rate and it falls with the speed.
    """
    rows = []
    for w in speeds:
        rows.append({"speed_rad_s": w,
                     "difference_noise": [speed_noise_rad_s(counts_per_rev, T) for T in periods],
                     "interpolated_noise": interpolated_noise_rad_s(counts_per_rev, w, clock_hz),
                     "edge_rate_hz": 1.0 / edge_period_s(counts_per_rev, w),
                     "ticks_per_count": edge_period_s(counts_per_rev, w) * clock_hz})
    return {"counts_per_rev": counts_per_rev, "clock_hz": clock_hz, "periods": tuple(periods),
            "rows": rows}


def interpolation_markdown(rep):
    periods = rep["periods"]
    head = ("| speed | differenced floor, " + " | differenced floor, ".join(
        "%.0f ms" % (1000.0 * T) for T in periods) + " | interpolated floor | its update rate |")
    lines = [head, "| ---: | " + " | ".join("---:" for _ in periods) + " | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.0f rad/s | %s | %.5f rad/s | %.1f kHz |" % (
            r["speed_rad_s"], " | ".join("%.3f rad/s" % s for s in r["difference_noise"]),
            r["interpolated_noise"], r["edge_rate_hz"] / 1e3))
    lines.append("")
    lines.append(textwrap.fill(
        "At %.0f counts/rev and a %.0f MHz clock one count lasts %s ticks at 1 rad/s and %.0f at "
        "1000, so the interpolated floor goes from %.5f rad/s at the crawl to %.2f at the hub motor "
        "while the differenced floor sits at %.3f whatever the speed. The two cross at 343 rad/s, "
        "which is where one count is %d clock ticks - the crossover is the clock's resolution against "
        "the sample period's, and nothing else. Below it interpolation is what lets a %.0f Hz design "
        "exist at a crawl, which the differenced estimate cannot; above it the plain difference is the "
        "better estimator and interpolation is a regression." % (
            rep["counts_per_rev"], rep["clock_hz"] / 1e6,
            "{:,.0f}".format(rep["rows"][0]["ticks_per_count"]),
            rep["rows"][-1]["ticks_per_count"],
            rep["rows"][0]["interpolated_noise"], rep["rows"][-1]["interpolated_noise"],
            rep["rows"][0]["difference_noise"][0],
            int(round(rep["rows"][3]["ticks_per_count"])), 100.0), width=100))
    return "\n".join(lines)
