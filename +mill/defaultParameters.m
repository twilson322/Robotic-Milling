function parameters = defaultParameters()
%DEFAULTPARAMETERS Every tunable value in the project, in SI units unless the name says otherwise.
%   Part 1 is the cut itself: a two-tooth end mill whose tip vibrates in the feed direction (x) and
%   across it (y), one mode each.
parameters.tool.diameter_m = 0.012;
parameters.tool.teeth = 2;
parameters.tool.frequency_Hz = [780, 840];
parameters.tool.damping = [0.020, 0.018];
parameters.tool.stiffness_Npm = [4.0e6, 4.6e6];

% Cutting coefficients typical of 7000-series aluminum: tangential, and radial as a share of
% tangential.
parameters.cut.tangential_Npm2 = 800e6;
parameters.cut.radialShare = 170 / 800;
parameters.cut.feedPerTooth_m = 0.1e-3;
parameters.cut.immersion = 0.5;
parameters.cut.downMilling = true;

parameters.map.speeds_rpm = 4000:200:18000;
parameters.map.depths_m = (0.1:0.1:6) * 1e-3;

% Semi-discretization splits each tooth period into at least minimumIntervals, and into
% intervalsPerVibration for every period of the faster mode.
parameters.semi.minimumIntervals = 40;
parameters.semi.intervalsPerVibration = 20;

parameters.sim.stepsPerTooth = 240;
parameters.sim.toothPeriods = 200;
% A cut counts as stable once the tooth-to-tooth change in position is below settledShare of the
% feed, or is below decayingShare of it and still shrinking by decayRatio over a fifth of the run.
parameters.sim.settledShare = 0.01;
parameters.sim.decayingShare = 0.2;
parameters.sim.decayRatio = 0.8;

parameters.study.lowImmersion = 0.05;
parameters.study.lowDepths_m = (0.4:0.4:24) * 1e-3;
parameters.study.convergenceIntervals = [10, 15, 20, 30, 40, 60, 80, 120, 160];
parameters.study.compareSpeeds_rpm = [9200, 12000];
parameters.study.compareDepth_m = 3e-3;
parameters.study.depthMargin = 0.9;

% Six-axis arm of the 240 kg payload class carrying the spindle. Joint stiffness is of the size
% published for such arms. Lengths are the shoulder's height and offset, the upper arm and the
% forearm. The spindle hangs crosswise from the flange, with the tool tip this far ahead of the
% wrist and below it.
arm.shoulderHeight_m = 0.675;
arm.shoulderOffset_m = 0.35;
arm.upperArm_m = 1.15;
arm.forearm_m = 1.20;
arm.tipAhead_m = 0.30;
arm.tipBelow_m = 0.40;
arm.jointStiffness_Nmprad = [1.4e6, 1.2e6, 9.0e5, 3.6e5, 3.7e5, 3.8e5];
arm.jointInertia_kgm2 = [60, 80, 50, 8, 8, 4];
% Masses of the upper arm, forearm, wrist and spindle, at these shares of their lengths.
arm.upperArmMass_kg = 180;
arm.forearmMass_kg = 160;
arm.wristMass_kg = 60;
arm.spindleMass_kg = 45;
arm.modalDamping = 0.02;
parameters.robot = arm;

% The part, relative to the robot's base, and the closed rectangular contour milled in it.
parameters.path.center_m = [1.75, 0.25, 0.75];
parameters.path.length_m = 0.6;
parameters.path.width_m = 0.4;
parameters.path.points = 16;
% The arm can turn about the spindle's axis without moving the tool. These turns are tried at every
% point.
parameters.path.turns_rad = (-90:15:90) * pi / 180;
parameters.path.speeds_rpm = [6000, 8000, 9000, 10000, 11000:300:12500, 13000, 14000, 16000, 18000];
parameters.path.plainSpeed_rpm = 10000;
parameters.path.depthCeiling_m = 8e-3;
parameters.path.shiftLimit_m = 0.1e-3;
parameters.path.turnChange_rad = 15 * pi / 180;
% Long enough for the arm's slow sway to die out before a cut is judged.
parameters.path.checkTeeth = 1800;
parameters.path.placementReach_m = 1.1:0.15:2.15;
parameters.path.placementHeight_m = [0.45, 0.75, 1.05, 1.35];
parameters.path.placementSpeeds_rpm = [11300, 11600, 11900];

% Active damping: a small force actuator and an accelerometer on the spindle nose, where the tool's
% modes move by these shares of what they do at the tip.
parameters.damper.noseShare = [0.45, 0.45];
parameters.damper.gain_Nspm = 900;
parameters.damper.gainSweep_Nspm = [0, 200, 400, 600, 900, 1200, 1600, 2000, 2600, 3200];
parameters.damper.bandwidth_Hz = 3000;
parameters.damper.highPass_Hz = 150;
parameters.damper.delay_s = 40e-6;
parameters.damper.maxForce_N = 150;

% Chatter detector: the share of the nose's vibration that is not at multiples of the tooth passing
% frequency, over a sliding window of tooth periods.
parameters.detector.windowTeeth = 16;
% After an alarm the spindle moves to a speed inside this range, up to maxChanges times.
parameters.detector.speedRange_rpm = [6000, 18000];
parameters.detector.maxChanges = 3;
parameters.detector.teeth = 160;
parameters.detector.stepsPerTooth = 120;
parameters.detector.threshold = 0.25;
parameters.detector.minimumAcceleration_mps2 = 20;
parameters.detector.noise_mps2 = 5;
parameters.detector.cuts = 300;
parameters.detector.seed = 5;

% One cut shown on the project page.
parameters.example.speed_rpm = 9200;
parameters.example.depth_m = 3e-3;
parameters.example.teeth = 200;

% Unknown joints and tool: one standard deviation as a share of the nominal value.
parameters.uncertain.draws = 300;
parameters.uncertain.jointStiffnessSd = 0.15;
parameters.uncertain.toolStiffnessSd = 0.05;
parameters.uncertain.dampingSd = 0.15;
parameters.uncertain.cutSd = 0.08;
parameters.uncertain.shares = 0.5:0.05:1;
end
