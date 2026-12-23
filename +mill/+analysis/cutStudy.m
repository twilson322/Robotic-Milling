function result = cutStudy(parameters)
%CUTSTUDY Two cuts of the same depth peakIndex two speeds, recorded in time: their vibration, how
%   often the teeth leave the material, and the spectrum of the vibration, with the
%   semi-discretization's convergence.
speeds = parameters.study.compareSpeeds_rpm;
out = mill.sim.simulateCuts(speeds, parameters.study.compareDepth_m * [1, 1], parameters, true);
stepsPerTooth = parameters.sim.stepsPerTooth;
last = size(out.y, 1) - 60 * stepsPerTooth + 1:size(out.y, 1);
result.speeds_rpm = speeds;
result.stable = out.stable.';
for cutIndex = 1:2
    y = out.y(last, cutIndex);
    result.peakToPeak_m(cutIndex) = max(y) - min(y);
    result.peakForce_N(cutIndex) = max(out.force(last, cutIndex));
    result.steadyForce_N(cutIndex) = parameters.study.compareDepth_m * ...
        parameters.cut.tangential_Npm2 * parameters.cut.feedPerTooth_m * ...
        hypot(1, parameters.cut.radialShare);
    step = out.step_s(cutIndex);
    result.time_s(:, cutIndex) = (0:12 * stepsPerTooth - 1).' * step;
    result.y_m(:, cutIndex) = out.y(last(1:12 * stepsPerTooth), cutIndex);
    window = 0.5 - 0.5 * cos(2 * pi * (0:numel(y) - 1).' / numel(y));
    spectrum = abs(fft((y - mean(y)) .* window)) / numel(y) * 4;
    frequency = (0:numel(y) - 1).' / (numel(y) * step);
    keep = 1:300;
    result.frequency_Hz(:, cutIndex) = frequency(keep);
    result.spectrum_m(:, cutIndex) = spectrum(keep);
    [~, peakIndex] = max(spectrum(keep));
    result.loudest_Hz(cutIndex) = frequency(peakIndex);
    result.toothPassing_Hz(cutIndex) = parameters.tool.teeth * speeds(cutIndex) / 60;
    % A tooth in its entry-to-exit arc that cuts nothing has jumped out of the material.
    [entry, leave] = mill.model.engagement(parameters);
    phase = mod(last - 1, stepsPerTooth) * 2 * pi / (parameters.tool.teeth * stepsPerTooth);
    inArc = (phase >= entry & phase < leave) | (phase + pi >= entry & phase + pi < leave);
    result.jumpedShare(cutIndex) = mean(~out.cutting(last(inArc), cutIndex));
end
speed = speeds(1);
result.intervals = parameters.study.convergenceIntervals;
result.limitByIntervals_m = zeros(size(result.intervals));
for cutIndex = 1:numel(result.intervals)
    result.limitByIntervals_m(cutIndex) = limitAt(speed, parameters, result.intervals(cutIndex));
end
result.defaultIntervals = max(parameters.semi.minimumIntervals, ...
    ceil(parameters.semi.intervalsPerVibration * max(parameters.tool.frequency_Hz) * 60 / ...
    (parameters.tool.teeth * speed)));
result.defaultLimit_m = limitAt(speed, parameters, result.defaultIntervals);
end

function depth = limitAt(speed, parameters, intervals)
low = 0;
high = parameters.map.depths_m(end);
while high - low > 1e-6
    middle = (low + high) / 2;
    if mill.stability.semiDiscretization(speed, middle, parameters, intervals) < 1
        low = middle;
    else
        high = middle;
    end
end
depth = low;
end
