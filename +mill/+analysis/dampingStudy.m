function study = dampingStudy(parameters)
%DAMPINGSTUDY What the spindle's active damper adds: the deepest stable cut across spindle speed
%   with and without it, the depth it gives as its gain grows, and what its force limit takes back
%   in simulation.
speeds = parameters.map.speeds_rpm(1:2:end);
ceiling = 25e-3;
plain = mill.robot.toolDynamics([], 0, parameters);
damped = mill.robot.toolDynamics([], 0, parameters, true);
study.parameters = parameters;
study.speeds_rpm = speeds;
study.plain_m = arrayfun(@(speed) mill.stability.deepestStable(speed, plain, parameters, ...
    ceiling), speeds);
study.damped_m = arrayfun(@(speed) mill.stability.deepestStable(speed, damped, parameters, ...
    ceiling), speeds);
study.gains = parameters.damper.gainSweep_Nspm;
for gainIndex = 1:numel(study.gains)
    variant = parameters;
    variant.damper.gain_Nspm = study.gains(gainIndex);
    dynamics = mill.robot.toolDynamics([], 0, variant, true);
    study.dampedStable(gainIndex) = max(real(eig(dynamics.A))) < 0;
    study.worstByGain_m(gainIndex) = 0;
    if study.dampedStable(gainIndex)
        study.worstByGain_m(gainIndex) = ...
            min(arrayfun(@(speed) mill.stability.deepestStable(speed, dynamics, variant, ...
            ceiling), speeds(1:3:end)));
    end
end
% Time-domain check at shares of the predicted limit, where the force limit starts to matter.
options = struct('teeth', 160, 'stepsPerTooth', 120, 'damper', true, 'react', false, 'tapTest', ...
    false, 'noise_mps2', 0);
study.checkSpeeds_rpm = [6000, 9200, 11800, 14000, 17000];
study.checkShares = 0.2:0.1:1.2;
for checkSpeedIndex = 1:numel(study.checkSpeeds_rpm)
    limit = mill.stability.deepestStable(study.checkSpeeds_rpm(checkSpeedIndex), damped, ...
        parameters, ceiling);
    study.checkLimit_m(checkSpeedIndex) = limit;
    for checkShareIndex = 1:numel(study.checkShares)
        run = mill.sim.simulateCut(study.checkSpeeds_rpm(checkSpeedIndex), ...
            study.checkShares(checkShareIndex) * limit, plain, parameters, options);
        study.checkStable(checkSpeedIndex, checkShareIndex) = run.stable;
        study.checkLimited(checkSpeedIndex, checkShareIndex) = run.limitedShare;
    end
end
end
