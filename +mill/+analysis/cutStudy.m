function r = cutStudy(p)
%CUTSTUDY Two cuts of the same depth at two speeds, recorded in time: their vibration, how often the teeth
%   leave the material, and the spectrum of the vibration, with the semi-discretization's convergence.
speeds = p.study.compareSpeeds_rpm;
out = mill.sim.simulateCuts(speeds, p.study.compareDepth_m * [1, 1], p, true);
S = p.sim.stepsPerTooth;
last = size(out.y, 1) - 60 * S + 1:size(out.y, 1);
r.speeds_rpm = speeds;
r.stable = out.stable.';
for k = 1:2
    y = out.y(last, k);
    r.peakToPeak_m(k) = max(y) - min(y);
    r.peakForce_N(k) = max(out.force(last, k));
    r.steadyForce_N(k) = p.study.compareDepth_m * p.cut.tangential_Npm2 * p.cut.feedPerTooth_m * hypot(1, p.cut.radialShare);
    dt = out.step_s(k);
    r.time_s(:, k) = (0:12 * S - 1).' * dt;
    r.y_m(:, k) = out.y(last(1:12 * S), k);
    window = 0.5 - 0.5 * cos(2 * pi * (0:numel(y) - 1).' / numel(y));
    spectrum = abs(fft((y - mean(y)) .* window)) / numel(y) * 4;
    frequency = (0:numel(y) - 1).' / (numel(y) * dt);
    keep = 1:300;
    r.frequency_Hz(:, k) = frequency(keep);
    r.spectrum_m(:, k) = spectrum(keep);
    [~, at] = max(spectrum(keep));
    r.loudest_Hz(k) = frequency(at);
    r.toothPassing_Hz(k) = p.tool.teeth * speeds(k) / 60;
    % A tooth in its entry-to-exit arc that cuts nothing has jumped out of the material.
    [entry, leave] = mill.model.engagement(p);
    phase = mod(last - 1, S) * 2 * pi / (p.tool.teeth * S);
    inArc = (phase >= entry & phase < leave) | (phase + pi >= entry & phase + pi < leave);
    r.jumpedShare(k) = mean(~out.cutting(last(inArc), k));
end
speed = speeds(1);
r.intervals = p.study.convergenceIntervals;
r.limitByIntervals_m = zeros(size(r.intervals));
for k = 1:numel(r.intervals)
    r.limitByIntervals_m(k) = limitAt(speed, p, r.intervals(k));
end
r.defaultIntervals = max(p.semi.minimumIntervals, ceil(p.semi.intervalsPerVibration * max(p.tool.frequency_Hz) * 60 / (p.tool.teeth * speed)));
r.defaultLimit_m = limitAt(speed, p, r.defaultIntervals);
end

function depth = limitAt(speed, p, intervals)
low = 0;
high = p.map.depths_m(end);
while high - low > 1e-6
    middle = (low + high) / 2;
    if mill.stability.semiDiscretization(speed, middle, p, intervals) < 1
        low = middle;
    else
        high = middle;
    end
end
depth = low;
end
