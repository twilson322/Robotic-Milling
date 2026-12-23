function p = defaultParameters()
%DEFAULTPARAMETERS Every tunable value in the project, in SI units unless the name says otherwise.
%   Part 1 is the cut itself: a two-tooth end mill whose tip vibrates in the feed direction (x) and across it
%   (y), one mode each.
p.tool.diameter_m = 0.012;
p.tool.teeth = 2;
p.tool.frequency_Hz = [780, 840];
p.tool.damping = [0.020, 0.018];
p.tool.stiffness_Npm = [4.0e6, 4.6e6];

% Cutting coefficients typical of 7000-series aluminum: tangential, and radial as a share of tangential.
p.cut.tangential_Npm2 = 800e6;
p.cut.radialShare = 170 / 800;
p.cut.feedPerTooth_m = 0.1e-3;
p.cut.immersion = 0.5;
p.cut.downMilling = true;

p.map.speeds_rpm = 4000:200:18000;
p.map.depths_m = (0.1:0.1:6) * 1e-3;

% Semi-discretization splits each tooth period into at least minimumIntervals, and into
% intervalsPerVibration for every period of the faster mode.
p.semi.minimumIntervals = 40;
p.semi.intervalsPerVibration = 20;

p.sim.stepsPerTooth = 240;
p.sim.toothPeriods = 200;
% A cut counts as stable once the tooth-to-tooth change in position is below settledShare of the feed, or is
% below decayingShare of it and still shrinking by decayRatio over a fifth of the run.
p.sim.settledShare = 0.01;
p.sim.decayingShare = 0.2;
p.sim.decayRatio = 0.8;

p.study.lowImmersion = 0.05;
p.study.lowDepths_m = (0.4:0.4:24) * 1e-3;
p.study.convergenceIntervals = [10, 15, 20, 30, 40, 60, 80, 120, 160];
p.study.compareSpeeds_rpm = [9200, 12000];
p.study.compareDepth_m = 3e-3;
p.study.depthMargin = 0.9;

% Six-axis arm of the 240 kg payload class carrying the spindle. Joint stiffness is of the size published
% for such arms. Lengths are the shoulder's height and offset, the upper arm and the forearm. The spindle hangs
% crosswise from the flange, with the tool tip this far ahead of the wrist and below it.
r.shoulderHeight_m = 0.675;
r.shoulderOffset_m = 0.35;
r.upperArm_m = 1.15;
r.forearm_m = 1.20;
r.tipAhead_m = 0.30;
r.tipBelow_m = 0.40;
r.jointStiffness_Nmprad = [1.4e6, 1.2e6, 9.0e5, 3.6e5, 3.7e5, 3.8e5];
r.jointInertia_kgm2 = [60, 80, 50, 8, 8, 4];
% Masses of the upper arm, forearm, wrist and spindle, at these shares of their lengths.
r.upperArmMass_kg = 180;
r.forearmMass_kg = 160;
r.wristMass_kg = 60;
r.spindleMass_kg = 45;
r.modalDamping = 0.02;
p.robot = r;

% The part, relative to the robot's base, and the closed rectangular contour milled in it.
p.path.center_m = [1.75, 0.25, 0.75];
p.path.length_m = 0.6;
p.path.width_m = 0.4;
p.path.points = 16;
% The arm can turn about the spindle's axis without moving the tool. These turns are tried at every point.
p.path.turns_rad = (-90:15:90) * pi / 180;
p.path.speeds_rpm = [6000, 8000, 9000, 10000, 11000:300:12500, 13000, 14000, 16000, 18000];
p.path.plainSpeed_rpm = 10000;
p.path.depthCeiling_m = 8e-3;
p.path.shiftLimit_m = 0.1e-3;
p.path.turnChange_rad = 15 * pi / 180;
% Long enough for the arm's slow sway to die out before a cut is judged.
p.path.checkTeeth = 1800;
p.path.placementReach_m = 1.1:0.15:2.15;
p.path.placementHeight_m = [0.45, 0.75, 1.05, 1.35];
p.path.placementSpeeds_rpm = [11300, 11600, 11900];

% Active damping: a small force actuator and an accelerometer on the spindle nose, where the tool's modes
% move by these shares of what they do at the tip.
p.damper.noseShare = [0.45, 0.45];
p.damper.gain_Nspm = 900;
p.damper.gainSweep_Nspm = [0, 200, 400, 600, 900, 1200, 1600, 2000, 2600, 3200];
p.damper.bandwidth_Hz = 3000;
p.damper.highPass_Hz = 150;
p.damper.delay_s = 40e-6;
p.damper.maxForce_N = 150;

% Chatter detector: the share of the nose's vibration that is not at multiples of the tooth passing
% frequency, over a sliding window of tooth periods.
p.detector.windowTeeth = 16;
% After an alarm the spindle moves to a speed inside this range, up to maxChanges times.
p.detector.speedRange_rpm = [6000, 18000];
p.detector.maxChanges = 3;
p.detector.teeth = 160;
p.detector.stepsPerTooth = 120;
p.detector.threshold = 0.25;
p.detector.minimumAcceleration_mps2 = 20;
p.detector.noise_mps2 = 5;
p.detector.cuts = 300;
p.detector.seed = 5;

% One cut shown on the project page.
p.example.speed_rpm = 9200;
p.example.depth_m = 3e-3;
p.example.teeth = 200;

% Unknown joints and tool: one standard deviation as a share of the nominal value.
p.uncertain.draws = 300;
p.uncertain.jointStiffnessSd = 0.15;
p.uncertain.toolStiffnessSd = 0.05;
p.uncertain.dampingSd = 0.15;
p.uncertain.cutSd = 0.08;
p.uncertain.shares = 0.5:0.05:1;
end
