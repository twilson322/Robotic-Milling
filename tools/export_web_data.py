"""Writes the milling page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""

import math
import sys
from types import SimpleNamespace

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
    return (
        study.speeds_rpm[at],
        study.frequencyLimit_m[at],
        study.semiLimit_m[at],
        study.simulatedLimit_m[at],
    )


def percent(share, digits=1):
    return f"{math.floor(100 * 10**digits * share) / 10**digits:.{digits}f}"


def three(s):
    return [
        {
            "name": "Method 1, average force",
            "y": rounded(MM * np.minimum(s.frequencyLimit_m, s.depths_m[-1]), 3),
        },
        {"name": "Method 2, tooth by tooth", "y": rounded(MM * s.semiLimit_m, 3)},
        {"name": "Method 3, simulation", "y": rounded(MM * s.simulatedLimit_m, 3)},
    ]


def load_results():
    study, parameters = load("map")
    shallow, _ = load("shallow")
    cuts, _ = load("cuts")
    low_speed, low_frequency, low_semi, _ = worst_miss(shallow)
    ratio = study.deepest_m / study.shallowest_m
    loud = 0
    quiet = 1
    return SimpleNamespace(
        study=study,
        parameters=parameters,
        cuts=cuts,
        low_frequency=low_frequency,
        low_semi=low_semi,
        ratio=ratio,
        loud=loud,
        quiet=quiet,
    )


def check_claims(results):
    step = results.study.depths_m[1] - results.study.depths_m[0]
    speed, frequency_limit, semi_limit, simulated_limit = worst_miss(results.study)
    multiple = results.cuts.loudest_Hz[results.loud] / results.cuts.toothPassing_Hz[results.loud]
    require(
        4 <= results.ratio < 5,
        "the best speed no longer cuts four times deeper; update the heading",
    )
    require(
        results.study.semiAgainstSimulated > 0.95 and results.study.allAgree < 0.95,
        "the agreement figures changed sides of 95%; update the text",
    )
    require(
        results.study.deepestSpeed_rpm == results.study.bestRemovalSpeed_rpm,
        "the deepest speed no longer removes the most metal",
    )
    require(
        abs(simulated_limit - semi_limit) <= 2.5 * step,
        "the simulation no longer backs semi-discretization at the averaged method's worst speed",
    )
    require(
        list(results.cuts.stable) == [0, 1],
        "the compared cuts are no longer one chattering and one quiet",
    )
    require(
        abs(results.cuts.peakForce_N[results.quiet] / results.cuts.steadyForce_N[results.quiet] - 1)
        < 0.005
        and results.cuts.jumpedShare[results.quiet] == 0,
        "the quiet cut's force no longer matches a rigid tool",
    )
    require(
        abs(multiple - round(multiple)) > 0.1,
        "the chatter frequency is now a multiple of the tooth rate",
    )
    require(
        results.cuts.peakToPeak_m[results.quiet] > 0.8 * results.cuts.peakToPeak_m[results.loud],
        "the quiet cut no longer shakes nearly as much",
    )


def numbers_for_text(results):
    return {
        "depthRatio": f"{results.ratio:.1f}",
        "deepestSpeed": grouped(results.study.deepestSpeed_rpm),
        "shallowestSpeed": grouped(results.study.shallowestSpeed_rpm),
        "deepestMm": f"{MM * results.study.deepest_m:.1f}",
        "shallowestMm": f"{MM * results.study.shallowest_m:.1f}",
        "removal": f"{60000000.0 * results.study.bestRemoval_m3ps:.0f}",
        "minSpeed": grouped(min(results.study.speeds_rpm)),
        "maxSpeed": grouped(max(results.study.speeds_rpm)),
        "mapCount": grouped(results.study.semi.size),
        "semiPercent": percent(results.study.semiAgainstSimulated),
        "allPercent": percent(results.study.allAgree),
        "lowImmersionPercent": f"{100 * results.parameters.study.lowImmersion:g}",
        "lowMissFrequencyMm": f"{MM * results.low_frequency:.0f}",
        "lowMissSemiMm": f"{MM * results.low_semi:.1f}",
        "diameterMm": f"{MM * results.parameters.tool.diameter_m:g}",
        "teeth": {2: "two", 3: "three", 4: "four"}[results.parameters.tool.teeth],
        "compareMm": f"{MM * results.parameters.study.compareDepth_m:g}",
        "loudSpeed": grouped(results.cuts.speeds_rpm[results.loud]),
        "quietSpeed": grouped(results.cuts.speeds_rpm[results.quiet]),
        "wallScale": str(WALL_SCALE),
    }


def main(site_folder, registry_path):
    results = load_results()
    check_claims(results)
    numbers = numbers_for_text(results)
    speeds = rounded(results.study.speeds_rpm, 0)
    ticks = [4000, 8000, 12000, 16000]
    charts = {
        "lobes": {
            "type": "line",
            "x": speeds,
            "xLabel": "Spindle speed, rpm",
            "yLabel": "Deepest stable cut, mm",
            "digits": 1,
            "xDigits": 0,
            "xTicks": ticks,
            "series": three(results.study),
            "yRange": [0, 5],
            "yTicks": [0, 1, 2, 3, 4, 5],
            "height": 300,
        },
        "force": None,
    }
    grid = np.arange(0, 1500, 10.0)
    spectra = [
        np.interp(grid, results.cuts.frequency_Hz[:, k], 1e6 * results.cuts.spectrum_m[:, k])
        for k in (results.quiet, results.loud)
    ]
    charts["force"] = {
        "type": "line",
        "x": rounded(grid, 0),
        "xLabel": "Frequency, Hz",
        "yLabel": "Size of the vibration, µm",
        "digits": 1,
        "xDigits": 0,
        "series": [
            {"name": f"{numbers['quietSpeed']} rpm, stable", "y": rounded(spectra[0], 2)},
            {"name": f"{numbers['loudSpeed']} rpm, chatter", "y": rounded(spectra[1], 2)},
        ],
        "height": 280,
    }
    every = 24
    extra = {
        "parameters": {key: plain(results.parameters)[key] for key in ("tool", "cut", "sim")},
        "wallScale": WALL_SCALE,
        "map": {
            "speeds": speeds,
            "depths_mm": rounded(MM * results.study.depths_m, 2),
            "stable": ["".join("1" if v else "0" for v in row) for row in results.study.semi],
            "limit_mm": rounded(MM * results.study.semiLimit_m, 2),
        },
        "study": {"removal": round(60000000.0 * float(results.study.bestRemoval_m3ps), 3)},
        "check": {
            "speeds": rounded(results.cuts.speeds_rpm, 0),
            "depth_m": results.parameters.study.compareDepth_m,
            "every": every,
            "y_um": [
                [float(f"{1e6 * v:.8g}") for v in results.cuts.y_m[::every, k]] for k in range(2)
            ],
            "stable": [int(v) for v in results.cuts.stable],
        },
    }
    arm, arm_charts, stations = arm_numbers()
    write(
        "robotic-milling",
        site_folder,
        registry_path,
        {**numbers, **arm},
        {**charts, **arm_charts},
        {**extra, **stations},
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
