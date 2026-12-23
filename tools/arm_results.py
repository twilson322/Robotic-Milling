"""Numbers, charts and station data for the cut on the arm (Part 2) and for damping and detection (Part 3)."""
import math

import numpy as np

from page_export import load, plain, require, rounded

MM = 1e3
UM = 1e6
DEGREES = 180 / math.pi


def removal(p, speed, depth):
    """Metal removed, cm³ per minute."""
    return 6e7 * depth * p.cut.immersion * p.tool.diameter_m * p.cut.feedPerTooth_m * p.tool.teeth * speed / 60


def rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def links(q, r):
    """Corner points of the arm from the base to the tool tip, as in mill.robot.kinematics."""
    turns = [(0, 0, 1), (0, 1, 0), (0, 1, 0), (1, 0, 0), (0, 1, 0), (1, 0, 0)]
    offsets = [(r.shoulderOffset_m, 0, r.shoulderHeight_m), (0, 0, r.upperArm_m), (r.forearm_m, 0, 0), (0, 0, 0), (0, 0, 0), (r.tipAhead_m, 0, 0), (0, 0, -r.tipBelow_m)]
    frame, at, points = np.eye(3), np.zeros(3), [np.zeros(3)]
    for joint, offset in enumerate(offsets):
        if joint < 6:
            frame = frame @ rotation(turns[joint], q[joint])
        if any(offset):
            at = at + frame @ np.array(offset)
            points.append(at)
    return points


def arm_numbers():
    study, p = load("posture")
    damping, _ = load("damping")
    detector, _ = load("detector")
    unsure, _ = load("uncertainty")
    example, _ = load("example")
    speeds = np.asarray(p.path.speeds_rpm, dtype=float)
    turns = DEGREES * np.asarray(p.path.turns_rad)
    plans = list(study.plans)
    plain_plan, speed_plan, posture_plan = plans
    gain_speed = speed_plan.depth_m / plain_plan.depth_m
    gain_posture = posture_plan.depth_m / speed_plan.depth_m
    require(gain_speed > 1.5 and 1 < gain_posture < 1.1, "speed no longer matters far more than posture; update the text")
    require(all(study.checkStable), "the chosen plan chatters somewhere in the simulation")
    require(not any(study.checkBeyond), "a cut 25% past the limit stays quiet")
    rows = np.arange(int(p.path.points))
    turn = np.asarray(posture_plan.turn, dtype=int) - 1
    chatter_limit = p.study.depthMargin * np.asarray(study.stable_m)[rows, turn, int(np.argmin(np.abs(speeds - posture_plan.speed_rpm)))]
    push_limit = p.path.shiftLimit_m / np.asarray(study.shift_mpm)[rows, turn]
    near = 1.03 * posture_plan.depth_m
    require((chatter_limit < near).any() and (push_limit < near).any(), "one limit alone now sets the plan's depth; update the text")
    placement, _ = load("placement")
    depths = MM * np.asarray(placement.depth_m, dtype=float)
    best = np.unravel_index(np.nanargmax(depths), depths.shape)
    alone = MM * float(damping.plain_m[np.argmin(np.abs(damping.speeds_rpm - 11800))])

    ratio = np.asarray(damping.damped_m) / np.asarray(damping.plain_m)
    require(ratio.min() > 1.2, "the damper no longer helps at every speed")
    gains = np.asarray(damping.gains, dtype=float)
    used = int(np.flatnonzero(gains == p.damper.gain_Nspm)[0])
    shares = np.asarray(damping.checkShares)
    held = np.asarray(damping.checkStable, dtype=bool)
    safe = min(float(shares[np.flatnonzero(~row)[0] - 1]) for row in held)

    clear = np.asarray(detector.clear, dtype=bool)
    chatter = np.asarray(detector.growth) > 1
    alarm = np.asarray(detector.alarmTooth) > 0
    called = clear & chatter & alarm
    settled = np.asarray(detector.reactStable, dtype=bool)[called].sum(axis=0)
    require(settled[1] > 1.5 * settled[0], "the two speed rules are closer now; update the text")
    could = np.asarray(detector.speedCouldHelp, dtype=bool)[called].sum()
    missed = clear & chatter & ~alarm
    missed_growth = np.asarray(detector.growth)[missed]
    seconds = lambda teeth, speed: 60 * teeth / (p.tool.teeth * speed)
    quiet_share = np.asarray(unsure.shareQuiet)
    safe_share = float(np.asarray(unsure.shares)[np.flatnonzero(quiet_share >= 0.95)[-1]])
    alone_run, speed_run, damper_run = list(example.runs)
    require(not alone_run.stable and speed_run.stable and damper_run.stable, "the shown cut no longer tells the story")
    numbers = {
        "armPlainMm": f"{MM * plain_plan.depth_m:.2f}", "armSpeedMm": f"{MM * speed_plan.depth_m:.2f}", "armPostureMm": f"{MM * posture_plan.depth_m:.2f}",
        "armPlainRpm": f"{plain_plan.speed_rpm:,.0f}", "armSpeedRpm": f"{speed_plan.speed_rpm:,.0f}", "armPostureRpm": f"{posture_plan.speed_rpm:,.0f}",
        "armSpeedGain": f"{gain_speed:.1f}", "armPostureGain": f"{100 * (gain_posture - 1):.0f}", "armRemoval": f"{removal(p, posture_plan.speed_rpm, posture_plan.depth_m):.0f}", "armPlainRemoval": f"{removal(p, plain_plan.speed_rpm, plain_plan.depth_m):.0f}",
        "armPoints": str(int(p.path.points)), "armTurns": str(len(turns)), "armStep": f"{DEGREES * p.path.turnChange_rad:.0f}", "armMargin": f"{100 * (1 - p.study.depthMargin):.0f}", "armShiftMm": f"{MM * p.path.shiftLimit_m:g}",
        "armPushMin": f"{MM * np.min(study.shift_mpm):.0f}", "armPushMax": f"{MM * np.max(study.shift_mpm):.0f}", "toolAloneMm": f"{alone:.1f}",
        "partReach": f"{p.path.center_m[0]:g}", "bestReach": f"{placement.reach_m[best[0]]:g}", "bestHeight": f"{placement.height_m[best[1]]:g}", "bestPlaceMm": f"{depths[best]:.2f}", "worstPlaceMm": f"{np.nanmin(depths):.2f}",
        "damperGain": f"{p.damper.gain_Nspm:g}", "damperForce": f"{p.damper.maxForce_N:g}", "damperWorstMm": f"{MM * np.min(damping.damped_m):.1f}", "damperPlainWorstMm": f"{MM * np.min(damping.plain_m):.1f}",
        "damperWorstGain": f"{np.min(damping.damped_m) / np.min(damping.plain_m):.1f}", "damperSafe": f"{100 * safe:.0f}", "damperLeast": f"{100 * (ratio.min() - 1):.0f}",
        "detectorCuts": str(int(p.detector.cuts)), "detectorClear": str(int(clear.sum())), "detectorChatter": str(int((clear & chatter).sum())), "detectorQuiet": str(int((clear & ~chatter).sum())),
        "detectorFalse": str(int((clear & ~chatter & alarm).sum())), "detectorMissed": str(int(missed.sum())), "detectorMissedGrowth": f"{100 * (np.median(missed_growth) - 1):.0f}", "detectorTeeth": f"{detector.medianAlarm:.0f}",
        "detectorMs": f"{1000 * seconds(detector.medianAlarm, 12000):.0f}", "settledOwn": str(int(settled[0])), "settledTap": str(int(settled[1])), "detectorCalled": str(int(called.sum())), "detectorCould": str(int(could)),
        "unsureDraws": str(int(p.uncertain.draws)), "unsureFull": f"{100 * quiet_share[-1]:.0f}", "unsureShare": f"{100 * safe_share:.0f}", "unsureMm": f"{MM * safe_share * posture_plan.depth_m:.2f}",
        "jointSpread": f"{100 * p.uncertain.jointStiffnessSd:g}", "toolSpread": f"{100 * p.uncertain.toolStiffnessSd:g}",
        "exampleRpm": f"{p.example.speed_rpm:,.0f}", "exampleMm": f"{MM * p.example.depth_m:g}", "exampleNew": f"{speed_run.finalSpeed_rpm:,.0f}",
    }
    fixed = np.asarray(study.allowed_m)[:, int(np.argmin(np.abs(turns))), :].min(axis=0)
    ticks = [4000, 8000, 12000, 16000]
    charts = {
        "plans": {"type": "table", "columns": ["Plan for the whole contour", "Spindle speed", "Depth", "Removal rate"],
                  "rows": [[plan.name, f"{plan.speed_rpm:,.0f} rpm", f"{MM * plan.depth_m:.2f} mm", f"{removal(p, plan.speed_rpm, plan.depth_m):.0f} cm³/min"] for plan in plans]},
        "armSpeeds": {"type": "line", "markers": True, "x": rounded(speeds, 0), "xLabel": "Spindle speed, rpm", "yLabel": "Deepest cut the whole contour allows, mm", "digits": 2, "xDigits": 0, "xTicks": [6000, 9000, 12000, 15000, 18000],
                      "series": [{"name": "Arm held in one posture", "y": rounded(MM * fixed, 3)}], "yRange": [0, 1.5], "yTicks": [0, 0.5, 1, 1.5], "height": 280},
        "placement": {"type": "line", "markers": True, "x": rounded(placement.reach_m, 2), "xLabel": "Distance from the robot's base to the part, m", "yLabel": "Deepest cut for the contour, mm", "digits": 2, "xDigits": 2,
                      "series": [{"name": f"Part {height:g} m up", "y": rounded(depths[:, k], 3)} for k, height in enumerate(placement.height_m)], "height": 280},
        "damped": {"type": "line", "x": rounded(damping.speeds_rpm, 0), "xLabel": "Spindle speed, rpm", "yLabel": "Deepest stable cut, mm", "digits": 1, "xDigits": 0, "xTicks": ticks,
                   "series": [{"name": "With the damper", "y": rounded(MM * np.asarray(damping.damped_m), 3)}, {"name": "Without", "y": rounded(MM * np.asarray(damping.plain_m), 3)}], "yRange": [0, 9], "yTicks": [0, 3, 6, 9], "height": 280},
        "detector": {"type": "table", "columns": ["What the spindle aims for after an alarm", "Chattering cuts that go quiet"],
                     "rows": [["The frequency of the chatter it hears", f"{settled[0]} of {called.sum()}"], ["The tool's own frequency, measured before cutting", f"{settled[1]} of {called.sum()}"], ["Best any speed in range could do", f"{could} of {called.sum()}"]]},
        "unsure": {"type": "line", "markers": True, "x": rounded(100 * np.asarray(unsure.shares), 0), "xLabel": "Depth, % of the planned depth", "yLabel": "Machines that stay quiet, %", "digits": 0, "xDigits": 0,
                   "series": [{"name": "Share of machines", "y": rounded(100 * quiet_share, 1)}], "references": [{"y": 95, "label": "95%"}], "yRange": [50, 100], "yTicks": [50, 60, 70, 80, 90, 100], "height": 260},
    }
    joints = np.asarray(study.joints_rad)
    stations = {
        "arm": {
            "turns": rounded(turns, 0), "points": [rounded(point, 3) for point in np.asarray(study.points_m)], "limit": round(MM * float(speed_plan.depth_m), 3),
            "part": {"center": rounded(p.path.center_m, 3), "size": [p.path.length_m, p.path.width_m]},
            "links": [[[rounded(corner, 3) for corner in links(joints[:, n, t], p.robot)] for t in range(len(turns))] for n in range(len(joints[0]))],
            "plans": [{"name": plan.name, "speed": round(float(plan.speed_rpm)), "depth": round(MM * float(plan.depth_m), 3), "turn": [int(t) - 1 for t in np.asarray(plan.turn)],
                       "allowed": [rounded(MM * row, 3) for row in np.asarray(study.allowed_m)[:, :, int(np.argmin(np.abs(speeds - plan.speed_rpm)))]]} for plan in plans],
        },
        "listen": {"depth": MM * p.example.depth_m, "window": int(p.detector.windowTeeth), "threshold": p.detector.threshold,
                   "runs": [{"tip": rounded(UM * run.tip_m, 1), "share": rounded(run.share, 3), "speed": rounded(run.speed_rpm, 0), "swing": rounded(UM * run.amplitude_m, 1), "alarm": int(run.alarmTooth), "stable": bool(run.stable)}
                            for run in (alone_run, speed_run, damper_run)]},
    }
    return numbers, charts, stations
