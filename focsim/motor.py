"""Example motor parameter sets.

These are plausible parameter sets for three motor sizes, written down so the
design and the simulation can be run and compared. They are NOT measured data and
NOT datasheet values for a specific product: change them to your own motor before
believing any number this tool prints.

Convention, used everywhere in this package:

    ke      back-EMF constant, V per mechanical rad/s   (V*s/rad)
    kt      torque constant, N*m per amp                (kt = ke for an ideal machine)
    iq      peak phase current, A
    vmax    Vdc / sqrt(3), the linear range of space-vector modulation,
            i.e. the largest line-to-neutral peak voltage available
    p       pole pairs, used only to report electrical frequency
"""

EXAMPLES = {
    "2207-drone": {
        "label": "2207 drone motor (drivetrain-scale)",
        "R_ohm": 0.120,
        "L_uh": 45.0,
        "ke": 0.00584,
        "J_kgm2": 5.0e-6,
        "B_nms": 1.0e-6,
        "vdc_v": 16.8,
        "pole_pairs": 7,
    },
    "5065-hub": {
        "label": "5065 hub motor (small vehicle)",
        "R_ohm": 0.050,
        "L_uh": 120.0,
        "ke": 0.0200,
        "J_kgm2": 1.2e-3,
        "B_nms": 2.0e-4,
        "vdc_v": 48.0,
        "pole_pairs": 7,
    },
    "servo-small": {
        "label": "small servo motor (high resistance)",
        "R_ohm": 0.800,
        "L_uh": 250.0,
        "ke": 0.0120,
        "J_kgm2": 2.0e-5,
        "B_nms": 5.0e-6,
        "vdc_v": 12.0,
        "pole_pairs": 4,
    },
}


def get(name):
    if name not in EXAMPLES:
        raise KeyError("unknown motor %r, try one of %s" % (name, ", ".join(EXAMPLES)))
    m = dict(EXAMPLES[name])
    m["name"] = name
    m["L"] = m["L_uh"] * 1e-6
    m["R"] = m["R_ohm"]
    m["vmax"] = m["vdc_v"] / 3 ** 0.5
    m["kt"] = m["ke"]
    m["J"] = m["J_kgm2"]
    m["B"] = m["B_nms"]
    m["electrical_hz_at"] = lambda wm: m["pole_pairs"] * wm / (2 * 3.141592653589793)
    return m
