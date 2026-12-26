"""Numbers, charts and station data for the cut on the arm (Part 2) and for damping and detection
(Part 3).
"""

import math
from types import SimpleNamespace

import numpy as np
from page_export import load, require, rounded

MM = 1e3
UM = 1e6
DEGREES = 180 / math.pi


def removal(parameters, speed, depth):
    """Metal removed, cm³ per minute."""
    return (
        60000000.0
        * depth
        * parameters.cut.immersion
        * parameters.tool.diameter_m
        * parameters.cut.feedPerTooth_m
        * parameters.tool.teeth
        * speed
        / 60
    )


def rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def links(q, r):
    """Corner points of the arm from the base to the tool tip, as in mill.robot.kinematics."""
    turns = [(0, 0, 1), (0, 1, 0), (0, 1, 0), (1, 0, 0), (0, 1, 0), (1, 0, 0)]
    offsets = [
        (r.shoulderOffset_m, 0, r.shoulderHeight_m),
        (0, 0, r.upperArm_m),
        (r.forearm_m, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (r.tipAhead_m, 0, 0),
        (0, 0, -r.tipBelow_m),
    ]
    frame, at, points = (np.eye(3), np.zeros(3), [np.zeros(3)])
    for joint, offset in enumerate(offsets):
        if joint < 6:
            frame = frame @ rotation(turns[joint], q[joint])
        if any(offset):
            at = at + frame @ np.array(offset)
            points.append(at)
    return points


def seconds(parameters, teeth, speed):
    return 60 * teeth / (parameters.tool.teeth * speed)


def load_arm_results():
    study, parameters = load("posture")
    damping, _ = load("damping")
    detector, _ = load("detector")
    unsure, _ = load("uncertainty")
    example, _ = load("example")
    speeds = np.asarray(parameters.path.speeds_rpm, dtype=float)
    turns = DEGREES * np.asarray(parameters.path.turns_rad)
    plans = list(study.plans)
    plain_plan, speed_plan, posture_plan = plans
    gain_speed = speed_plan.depth_m / plain_plan.depth_m
    gain_posture = posture_plan.depth_m / speed_plan.depth_m
    placement, _ = load("placement")
    depths = MM * np.asarray(placement.depth_m, dtype=float)
    clear = np.asarray(detector.clear, dtype=bool)
    chatter = np.asarray(detector.growth) > 1
    alarm = np.asarray(detector.alarmTooth) > 0
    called = clear & chatter & alarm
    settled = np.asarray(detector.reactStable, dtype=bool)[called].sum(axis=0)
    quiet_share = np.asarray(unsure.shareQuiet)
    alone_run, speed_run, damper_run = list(example.runs)
    return SimpleNamespace(
        study=study,
        parameters=parameters,
        damping=damping,
        detector=detector,
        unsure=unsure,
        speeds=speeds,
        turns=turns,
        plans=plans,
        plain_plan=plain_plan,
        speed_plan=speed_plan,
        posture_plan=posture_plan,
        gain_speed=gain_speed,
        gain_posture=gain_posture,
        placement=placement,
        depths=depths,
        clear=clear,
        chatter=chatter,
        alarm=alarm,
        called=called,
        settled=settled,
        quiet_share=quiet_share,
        alone_run=alone_run,
        speed_run=speed_run,
        damper_run=damper_run,
    )


def plans_table(results):
    return {
        "type": "table",
        "columns": ["Plan for the whole path", "Spindle speed", "Depth", "Metal removed"],
        "rows": [
            [
                plan.name,
                f"{plan.speed_rpm:,.0f} rpm",
                f"{MM * plan.depth_m:.2f} mm",
                f"{removal(results.parameters, plan.speed_rpm, plan.depth_m):.0f} cm³/min",
            ]
            for plan in results.plans
        ],
    }


def placement_chart(results):
    return {
        "type": "line",
        "markers": True,
        "x": rounded(results.placement.reach_m, 2),
        "xLabel": "Distance from the robot's base to the part, m",
        "yLabel": "Deepest stable cut for the path, mm",
        "digits": 2,
        "xDigits": 2,
        "series": [
            {"name": f"Part {height:g} m up", "y": rounded(results.depths[:, k], 3)}
            for k, height in enumerate(results.placement.height_m)
        ],
        "height": 280,
    }


def damped_chart(results):
    ticks = [4000, 8000, 12000, 16000]
    return {
        "type": "line",
        "x": rounded(results.damping.speeds_rpm, 0),
        "xLabel": "Spindle speed, rpm",
        "yLabel": "Deepest stable cut, mm",
        "digits": 1,
        "xDigits": 0,
        "xTicks": ticks,
        "series": [
            {"name": "With the device", "y": rounded(MM * np.asarray(results.damping.damped_m), 3)},
            {"name": "Without", "y": rounded(MM * np.asarray(results.damping.plain_m), 3)},
        ],
        "yRange": [0, 9],
        "yTicks": [0, 3, 6, 9],
        "height": 280,
    }


def detector_table(results):
    could = np.asarray(results.detector.speedCouldHelp, dtype=bool)[results.called].sum()
    return {
        "type": "table",
        "columns": ["How the robot picks the new speed", "Cuts that become stable"],
        "rows": [
            ["From the measured vibration", f"{results.settled[0]} of {results.called.sum()}"],
            [
                "From the tool's own vibration, measured before",
                f"{results.settled[1]} of {results.called.sum()}",
            ],
            ["Best possible", f"{could} of {results.called.sum()}"],
        ],
    }


def unsure_chart(results):
    return {
        "type": "line",
        "markers": True,
        "x": rounded(100 * np.asarray(results.unsure.shares), 0),
        "xLabel": "Depth, % of the planned depth",
        "yLabel": "Robots that stay stable, %",
        "digits": 0,
        "xDigits": 0,
        "series": [{"name": "Stable robots", "y": rounded(100 * results.quiet_share, 1)}],
        "references": [{"y": 95, "label": "95%"}],
        "yRange": [50, 100],
        "yTicks": [50, 60, 70, 80, 90, 100],
        "height": 260,
    }


def check_arm_claims(results):
    rows = np.arange(int(results.parameters.path.points))
    turn = np.asarray(results.posture_plan.turn, dtype=int) - 1
    chatter_limit = (
        results.parameters.study.depthMargin
        * np.asarray(results.study.stable_m)[
            rows, turn, int(np.argmin(np.abs(results.speeds - results.posture_plan.speed_rpm)))
        ]
    )
    push_limit = (
        results.parameters.path.shiftLimit_m / np.asarray(results.study.shift_mpm)[rows, turn]
    )
    near = 1.03 * results.posture_plan.depth_m
    ratio = np.asarray(results.damping.damped_m) / np.asarray(results.damping.plain_m)
    require(
        results.gain_speed > 1.5 and 1 < results.gain_posture < 1.1,
        "speed no longer matters far more than posture; update the text",
    )
    require(all(results.study.checkStable), "the chosen plan chatters somewhere in the simulation")
    require(not any(results.study.checkBeyond), "a cut 25% past the limit stays quiet")
    require(
        (chatter_limit < near).any() and (push_limit < near).any(),
        "one limit alone now sets the plan's depth; update the text",
    )
    require(ratio.min() > 1.2, "the damper no longer helps at every speed")
    require(
        results.settled[1] > 1.5 * results.settled[0],
        "the two speed rules are closer now; update the text",
    )
    require(
        not results.alone_run.stable and results.speed_run.stable and results.damper_run.stable,
        "the shown cut no longer tells the story",
    )


def arm_numbers_for_text(results):
    best = np.unravel_index(np.nanargmax(results.depths), results.depths.shape)
    missed = results.clear & results.chatter & ~results.alarm
    safe_share = float(
        np.asarray(results.unsure.shares)[np.flatnonzero(results.quiet_share >= 0.95)[-1]]
    )
    return {
        "armPlainMm": f"{MM * results.plain_plan.depth_m:.2f}",
        "armSpeedMm": f"{MM * results.speed_plan.depth_m:.2f}",
        "armPostureMm": f"{MM * results.posture_plan.depth_m:.2f}",
        "armPlainRpm": f"{results.plain_plan.speed_rpm:,.0f}",
        "armSpeedRpm": f"{results.speed_plan.speed_rpm:,.0f}",
        "armSpeedGain": f"{results.gain_speed:.1f}",
        "armPostureGain": f"{100 * (results.gain_posture - 1):.0f}",
        "armPoints": str(int(results.parameters.path.points)),
        "armPushMin": f"{MM * np.min(results.study.shift_mpm):.0f}",
        "armPushMax": f"{MM * np.max(results.study.shift_mpm):.0f}",
        "partReach": f"{results.parameters.path.center_m[0]:g}",
        "bestReach": f"{results.placement.reach_m[best[0]]:g}",
        "bestPlaceMm": f"{results.depths[best]:.2f}",
        "damperWorstMm": f"{MM * np.min(results.damping.damped_m):.1f}",
        "damperPlainWorstMm": f"{MM * np.min(results.damping.plain_m):.1f}",
        "damperWorstGain": f"{np.min(results.damping.damped_m) / np.min(results.damping.plain_m):.1f}",
        "detectorCuts": str(int(results.parameters.detector.cuts)),
        "detectorChatter": str(int((results.clear & results.chatter).sum())),
        "detectorFalse": str(int((results.clear & ~results.chatter & results.alarm).sum())),
        "detectorMissed": str(int(missed.sum())),
        "detectorMs": f"{1000 * seconds(results.parameters, results.detector.medianAlarm, 12000):.0f}",
        "settledOwn": str(int(results.settled[0])),
        "settledTap": str(int(results.settled[1])),
        "detectorCalled": str(int(results.called.sum())),
        "unsureDraws": str(int(results.parameters.uncertain.draws)),
        "unsureFull": f"{100 * results.quiet_share[-1]:.0f}",
        "unsureShare": f"{100 * safe_share:.0f}",
    }


def arm_numbers():
    results = load_arm_results()
    check_arm_claims(results)
    numbers = arm_numbers_for_text(results)
    np.asarray(results.study.allowed_m)[:, int(np.argmin(np.abs(results.turns))), :].min(axis=0)
    charts = {
        "plans": plans_table(results),
        "placement": placement_chart(results),
        "damped": damped_chart(results),
        "detector": detector_table(results),
        "unsure": unsure_chart(results),
    }
    joints = np.asarray(results.study.joints_rad)
    stations = {
        "arm": {
            "turns": rounded(results.turns, 0),
            "points": [rounded(point, 3) for point in np.asarray(results.study.points_m)],
            "limit": round(MM * float(results.speed_plan.depth_m), 3),
            "part": {
                "center": rounded(results.parameters.path.center_m, 3),
                "size": [results.parameters.path.length_m, results.parameters.path.width_m],
            },
            "links": [
                [
                    [
                        rounded(corner, 3)
                        for corner in links(joints[:, n, t], results.parameters.robot)
                    ]
                    for t in range(len(results.turns))
                ]
                for n in range(len(joints[0]))
            ],
            "plans": [
                {
                    "name": plan.name,
                    "speed": round(float(plan.speed_rpm)),
                    "depth": round(MM * float(plan.depth_m), 3),
                    "turn": [int(t) - 1 for t in np.asarray(plan.turn)],
                    "allowed": [
                        rounded(MM * row, 3)
                        for row in np.asarray(results.study.allowed_m)[
                            :, :, int(np.argmin(np.abs(results.speeds - plan.speed_rpm)))
                        ]
                    ],
                }
                for plan in results.plans
            ],
        },
        "listen": {
            "depth": MM * results.parameters.example.depth_m,
            "window": int(results.parameters.detector.windowTeeth),
            "threshold": results.parameters.detector.threshold,
            "runs": [
                {
                    "tip": rounded(UM * run.tip_m, 1),
                    "share": rounded(run.share, 3),
                    "speed": rounded(run.speed_rpm, 0),
                    "swing": rounded(UM * run.amplitude_m, 1),
                    "alarm": int(run.alarmTooth),
                    "stable": bool(run.stable),
                }
                for run in (results.alone_run, results.speed_run, results.damper_run)
            ],
        },
    }
    return numbers, charts, stations
