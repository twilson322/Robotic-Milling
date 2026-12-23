function study = detectorStudy(parameters)
%DETECTORSTUDY The chatter detector on random cuts, judged against semi-discretization, and the
%   spindle speed change it makes, aimed first at the chatter's own frequency and then at the tool's
%   measured one. Cuts within 5% of the stability limit are left out of the count of right and wrong
%   calls, because there either answer is fair.
detector = parameters.detector;
rand('state', detector.seed); %#ok<RAND>
randn('state', detector.seed); %#ok<RAND>
dynamics = mill.robot.toolDynamics([], 0, parameters);
speeds = parameters.detector.speedRange_rpm(1) + diff(parameters.detector.speedRange_rpm) * ...
    rand(detector.cuts, 1);
depths = (0.5 + 4.5 * rand(detector.cuts, 1)) * 1e-3;
options = struct('teeth', detector.teeth, 'stepsPerTooth', detector.stepsPerTooth, 'damper', ...
    false, 'react', false, 'tapTest', false, 'noise_mps2', detector.noise_mps2);
reacting = options;
reacting.react = true;
study.parameters = parameters;
study.speeds_rpm = speeds;
study.depths_m = depths;
for cutIndex = 1:detector.cuts
    study.growth(cutIndex, 1) = mill.stability.growthPerTooth(speeds(cutIndex), ...
        depths(cutIndex), dynamics, parameters);
    run = mill.sim.simulateCut(speeds(cutIndex), depths(cutIndex), dynamics, parameters, options);
    study.alarmTooth(cutIndex, 1) = run.alarmTooth;
    study.alarmAmplitude_m(cutIndex, 1) = run.alarmAmplitude_m;
    study.finalAmplitude_m(cutIndex, 1) = run.amplitude_m(end);
    study.reactStable(cutIndex, 1:2) = false;
    study.reactSpeed_rpm(cutIndex, 1:2) = speeds(cutIndex);
    if run.alarmTooth
        for rule = 1:2
            reacting.tapTest = rule == 2;
            run = mill.sim.simulateCut(speeds(cutIndex), depths(cutIndex), dynamics, parameters, ...
                reacting);
            study.reactStable(cutIndex, rule) = run.stable;
            study.reactSpeed_rpm(cutIndex, rule) = run.finalSpeed_rpm;
        end
    end
end
clear_ = study.growth < 0.95 | study.growth > 1.05;
chatter = study.growth > 1;
study.clear = clear_;
study.falseAlarms = sum(clear_ & ~chatter & study.alarmTooth > 0) / sum(clear_ & ~chatter);
study.missed = sum(clear_ & chatter & study.alarmTooth == 0) / sum(clear_ & chatter);
study.medianAlarm = median(study.alarmTooth(clear_ & chatter & study.alarmTooth > 0));
% Whether any speed in range would have been stable at the cut's depth.
grid = parameters.detector.speedRange_rpm(1):200:parameters.detector.speedRange_rpm(2);
study.speedCouldHelp = ...
    arrayfun(@(depth) any(arrayfun(@(speed) mill.stability.growthPerTooth(speed, depth, ...
    dynamics, parameters) < 1, grid)), depths);
end
