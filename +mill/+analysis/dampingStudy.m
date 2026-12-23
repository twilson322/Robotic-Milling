function study = dampingStudy(p)
%DAMPINGSTUDY What the spindle's active damper adds: the deepest stable cut across spindle speed with and
%   without it, the depth it gives as its gain grows, and what its force limit takes back in simulation.
speeds = p.map.speeds_rpm(1:2:end);
ceiling = 25e-3;
plain = mill.robot.toolDynamics([], 0, p);
damped = mill.robot.toolDynamics([], 0, p, true);
study.parameters = p;
study.speeds_rpm = speeds;
study.plain_m = arrayfun(@(s) mill.stability.deepestStable(s, plain, p, ceiling), speeds);
study.damped_m = arrayfun(@(s) mill.stability.deepestStable(s, damped, p, ceiling), speeds);
study.gains = p.damper.gainSweep_Nspm;
for k = 1:numel(study.gains)
    q = p;
    q.damper.gain_Nspm = study.gains(k);
    dynamics = mill.robot.toolDynamics([], 0, q, true);
    study.dampedStable(k) = max(real(eig(dynamics.A))) < 0;
    study.worstByGain_m(k) = 0;
    if study.dampedStable(k)
        study.worstByGain_m(k) = min(arrayfun(@(s) mill.stability.deepestStable(s, dynamics, q, ceiling), speeds(1:3:end)));
    end
end
% Time-domain check at shares of the predicted limit, where the force limit starts to matter.
options = struct('teeth', 160, 'stepsPerTooth', 120, 'damper', true, 'react', false, 'tapTest', false, 'noise_mps2', 0);
study.checkSpeeds_rpm = [6000, 9200, 11800, 14000, 17000];
study.checkShares = 0.2:0.1:1.2;
for a = 1:numel(study.checkSpeeds_rpm)
    limit = mill.stability.deepestStable(study.checkSpeeds_rpm(a), damped, p, ceiling);
    study.checkLimit_m(a) = limit;
    for b = 1:numel(study.checkShares)
        run = mill.sim.simulateCut(study.checkSpeeds_rpm(a), study.checkShares(b) * limit, plain, p, options);
        study.checkStable(a, b) = run.stable;
        study.checkLimited(a, b) = run.limitedShare;
    end
end
end
