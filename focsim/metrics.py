"""Step-response metrics taken from a simulated trace."""


def _values(trace, key):
    return [p["t"] for p in trace], [p[key] for p in trace]


def step_metrics(trace, key, target, band=0.02):
    """Rise time 10-90%, overshoot, settling time to a band, and final error.

    Times are in seconds. A trace that never reaches 90% of the target returns None
    for the rise time rather than a made-up number.
    """
    ts, vs = _values(trace, key)
    if not vs:
        return {}
    start = vs[0]
    span = target - start
    final = vs[-1]
    if span == 0:
        return {"final": final, "error": final - target}

    def crossing(level):
        for t, v in zip(ts, vs):
            if (v - start) >= level * span:
                return t
        return None

    t10 = crossing(0.10)
    t90 = crossing(0.90)
    peak = max(vs) if span > 0 else min(vs)
    overshoot_pct = (peak - target) / abs(span) * 100.0 if span > 0 else (target - peak) / abs(span) * 100.0
    tol = abs(span) * band
    settle = None
    for i in range(len(vs) - 1, -1, -1):
        if abs(vs[i] - target) > tol:
            settle = ts[min(i + 1, len(ts) - 1)]
            break
    return {
        "rise_s": (t90 - t10) if (t10 is not None and t90 is not None) else None,
        "t10": t10,
        "t90": t90,
        "overshoot_pct": max(0.0, overshoot_pct),
        "settling_s": settle,
        "final": final,
        "error": final - target,
    }


def disturbance_dip(trace, key, target, load_time):
    """Worst dip below target after the load step, and the time to come back inside 2%."""
    before = [p for p in trace if p["t"] <= load_time]
    after = [p for p in trace if p["t"] > load_time]
    if not before or not after:
        return {}
    base = before[-1][key]
    dip = min(p[key] for p in after)
    tol = abs(target) * 0.02
    recover = None
    for p in after:
        if abs(p[key] - base) <= tol:
            recover = p["t"] - load_time
            break
    return {
        "base": base,
        "dip": dip,
        "dip_pct": (base - dip) / base * 100.0 if base else None,
        "recovery_s": recover,
    }
