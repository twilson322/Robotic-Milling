function study = detectorStudy(p)
%DETECTORSTUDY The chatter detector on random cuts, judged against semi-discretization, and the spindle
%   speed change it makes, aimed first at the chatter's own frequency and then at the tool's measured one. Cuts within 5% of the stability limit are left out of the count of right and
%   wrong calls, because there either answer is fair.
d = p.detector;
rand('state', d.seed); %#ok<RAND>
randn('state', d.seed); %#ok<RAND>
dynamics = mill.robot.toolDynamics([], 0, p);
speeds = p.detector.speedRange_rpm(1) + diff(p.detector.speedRange_rpm) * rand(d.cuts, 1);
depths = (0.5 + 4.5 * rand(d.cuts, 1)) * 1e-3;
options = struct('teeth', d.teeth, 'stepsPerTooth', d.stepsPerTooth, 'damper', false, 'react', false, 'tapTest', false, 'noise_mps2', d.noise_mps2);
reacting = options;
reacting.react = true;
study.parameters = p;
study.speeds_rpm = speeds;
study.depths_m = depths;
for k = 1:d.cuts
    study.growth(k, 1) = mill.stability.growthPerTooth(speeds(k), depths(k), dynamics, p);
    run = mill.sim.simulateCut(speeds(k), depths(k), dynamics, p, options);
    study.alarmTooth(k, 1) = run.alarmTooth;
    study.alarmAmplitude_m(k, 1) = run.alarmAmplitude_m;
    study.finalAmplitude_m(k, 1) = run.amplitude_m(end);
    study.reactStable(k, 1:2) = false;
    study.reactSpeed_rpm(k, 1:2) = speeds(k);
    if run.alarmTooth
        for rule = 1:2
            reacting.tapTest = rule == 2;
            run = mill.sim.simulateCut(speeds(k), depths(k), dynamics, p, reacting);
            study.reactStable(k, rule) = run.stable;
            study.reactSpeed_rpm(k, rule) = run.finalSpeed_rpm;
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
grid = p.detector.speedRange_rpm(1):200:p.detector.speedRange_rpm(2);
study.speedCouldHelp = arrayfun(@(depth) any(arrayfun(@(s) mill.stability.growthPerTooth(s, depth, dynamics, p) < 1, grid)), depths);
end
