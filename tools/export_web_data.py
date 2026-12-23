"""Writes the milling page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""
import math
import sys

import numpy as np

from arm_results import arm_numbers
from page_export import load, plain, require, rounded, write

MM = 1e3
WALL_SCALE = 3


def grouped(value):
    return f"{value:,.0f}"


def worst_miss(study):
    """The speed where the averaged method overestimates the depth limit the most."""
    at = int(np.argmax(study.frequencyLimit_m / study.semiLimit_m))
    return study.speeds_rpm[at], study.frequencyLimit_m[at], study.semiLimit_m[at], study.simulatedLimit_m[at]


def percent(share, digits=1):
    return f"{math.floor(100 * 10 ** digits * share) / 10 ** digits:.{digits}f}"


def main(site_folder, registry_path):
    study, p = load("map")
    shallow, _ = load("shallow")
    cuts, _ = load("cuts")
    step = study.depths_m[1] - study.depths_m[0]
    speed, frequency_limit, semi_limit, simulated_limit = worst_miss(study)
    low_speed, low_frequency, low_semi, _ = worst_miss(shallow)
    ratio = study.deepest_m / study.shallowest_m
    loud, quiet = 0, 1

    require(4 <= ratio < 5, "the best speed no longer cuts four times deeper; update the heading")
    require(study.semiAgainstSimulated > 0.95 and study.allAgree < 0.95, "the agreement figures changed sides of 95%; update the text")
    require(study.deepestSpeed_rpm == study.bestRemovalSpeed_rpm, "the deepest speed no longer removes the most metal")
    require(abs(simulated_limit - semi_limit) <= 2.5 * step, "the simulation no longer backs semi-discretization at the averaged method's worst speed")
    require(list(cuts.stable) == [0, 1], "the compared cuts are no longer one chattering and one quiet")
    require(abs(cuts.peakForce_N[quiet] / cuts.steadyForce_N[quiet] - 1) < 0.005 and cuts.jumpedShare[quiet] == 0, "the quiet cut's force no longer matches a rigid tool")
    multiple = cuts.loudest_Hz[loud] / cuts.toothPassing_Hz[loud]
    require(abs(multiple - round(multiple)) > 0.1, "the chatter frequency is now a multiple of the tooth rate")
    require(cuts.peakToPeak_m[quiet] > 0.8 * cuts.peakToPeak_m[loud], "the quiet cut no longer shakes nearly as much")

    finest = cuts.limitByIntervals_m[-1]
    numbers = {
        "depthRatio": f"{ratio:.1f}", "deepestSpeed": grouped(study.deepestSpeed_rpm), "shallowestSpeed": grouped(study.shallowestSpeed_rpm),
        "deepestMm": f"{MM * study.deepest_m:.1f}", "shallowestMm": f"{MM * study.shallowest_m:.1f}", "removal": f"{6e7 * study.bestRemoval_m3ps:.0f}",
        "minSpeed": grouped(min(study.speeds_rpm)), "maxSpeed": grouped(max(study.speeds_rpm)), "mapCount": grouped(study.semi.size),
        "semiPercent": percent(study.semiAgainstSimulated), "frequencyPercent": percent(study.frequencyAgainstSimulated), "allPercent": percent(study.allAgree),
        "offsetMm": f"{MM * step * study.largestOffset_steps:.1f}", "missSpeed": grouped(speed), "missFrequencyMm": f"{MM * frequency_limit:.1f}", "missSemiMm": f"{MM * semi_limit:.1f}",
        "lowImmersionPercent": f"{100 * p.study.lowImmersion:g}", "lowMissSpeed": grouped(low_speed), "lowMissFrequencyMm": f"{MM * low_frequency:.0f}", "lowMissSemiMm": f"{MM * low_semi:.1f}",
        "diameterMm": f"{MM * p.tool.diameter_m:g}", "teeth": {2: "two", 3: "three", 4: "four"}[p.tool.teeth], "modeX": f"{p.tool.frequency_Hz[0]:g}", "modeY": f"{p.tool.frequency_Hz[1]:g}",
        "compareMm": f"{MM * p.study.compareDepth_m:g}", "loudSpeed": grouped(cuts.speeds_rpm[loud]), "quietSpeed": grouped(cuts.speeds_rpm[quiet]),
        "loudForce": f"{cuts.peakForce_N[loud]:.0f}", "quietForce": f"{cuts.peakForce_N[quiet]:.0f}", "jumpPercent": f"{100 * cuts.jumpedShare[loud]:.0f}",
        "loudFrequency": f"{cuts.loudest_Hz[loud]:.0f}", "loudTooth": f"{cuts.toothPassing_Hz[loud]:.0f}", "quietShakeUm": f"{1e6 * cuts.peakToPeak_m[quiet]:.0f}",
        "defaultIntervals": f"{cuts.defaultIntervals:g}", "convergencePercent": f"{math.ceil(1000 * abs(cuts.defaultLimit_m / finest - 1)) / 10:.1f}",
        "decayingPercent": f"{100 * p.sim.decayingShare:g}", "wallScale": str(WALL_SCALE),
    }
    speeds = rounded(study.speeds_rpm, 0)
    three = lambda s: [{"name": "Averaged over a turn", "y": rounded(MM * np.minimum(s.frequencyLimit_m, s.depths_m[-1]), 3)},
                       {"name": "Semi-discretization", "y": rounded(MM * s.semiLimit_m, 3)}, {"name": "Simulation", "y": rounded(MM * s.simulatedLimit_m, 3)}]
    ticks = [4000, 8000, 12000, 16000]
    charts = {
        "lobes": {"type": "line", "x": speeds, "xLabel": "Spindle speed, rpm", "yLabel": "Deepest stable cut, mm", "digits": 1, "xDigits": 0, "xTicks": ticks, "series": three(study), "yRange": [0, 5], "yTicks": [0, 1, 2, 3, 4, 5], "height": 300},
        "shallow": {"type": "line", "x": speeds, "xLabel": "Spindle speed, rpm", "yLabel": "Deepest stable cut, mm", "digits": 1, "xDigits": 0, "xTicks": ticks, "series": three(shallow), "yRange": [0, 25], "yTicks": [0, 5, 10, 15, 20, 25], "height": 300},
        "force": None,
        "convergence": {"type": "line", "x": rounded(cuts.intervals, 0), "logX": True, "xLabel": "Intervals per tooth period", "yLabel": "Depth limit, mm", "digits": 3, "xDigits": 0, "markers": True,
                        "xTicks": [10, 20, 40, 80, 160], "series": [{"name": "Depth limit", "y": rounded(MM * cuts.limitByIntervals_m, 4)}], "yRange": [1.8, 2.1], "yTicks": [1.8, 1.9, 2.0, 2.1], "height": 260},
    }
    grid = np.arange(0, 1500, 10.0)
    spectra = [np.interp(grid, cuts.frequency_Hz[:, k], 1e6 * cuts.spectrum_m[:, k]) for k in (quiet, loud)]
    charts["force"] = {"type": "line", "x": rounded(grid, 0), "xLabel": "Frequency, Hz", "yLabel": "Vibration across the feed, µm", "digits": 1, "xDigits": 0,
                       "series": [{"name": f"{numbers['quietSpeed']} rpm, quiet", "y": rounded(spectra[0], 2)}, {"name": f"{numbers['loudSpeed']} rpm, chatter", "y": rounded(spectra[1], 2)}], "height": 280}

    every = 24
    extra = {
        "parameters": {key: plain(p)[key] for key in ("tool", "cut", "sim")}, "wallScale": WALL_SCALE,
        "map": {"speeds": speeds, "depths_mm": rounded(MM * study.depths_m, 2), "stable": ["".join("1" if v else "0" for v in row) for row in study.semi], "limit_mm": rounded(MM * study.semiLimit_m, 2)},
        "study": {"removal": round(6e7 * float(study.bestRemoval_m3ps), 3)},
        "check": {"speeds": rounded(cuts.speeds_rpm, 0), "depth_m": p.study.compareDepth_m, "every": every,
                  "y_um": [[float(f"{1e6 * v:.8g}") for v in cuts.y_m[::every, k]] for k in range(2)], "stable": [int(v) for v in cuts.stable]},
    }
    arm, arm_charts, stations = arm_numbers()
    write("robotic-milling", site_folder, registry_path, {**numbers, **arm}, {**charts, **arm_charts}, {**extra, **stations})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
