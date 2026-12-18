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
