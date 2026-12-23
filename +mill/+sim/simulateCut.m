function out = simulateCut(speed_rpm, depth_m, dynamics, parameters, options)
%SIMULATECUT One cut with any linear tool dynamics, the damper's force limit, and the chatter
%   detector. The chip is measured from the surface the last teeth left, as in
%   mill.sim.simulateCuts, and the linear dynamics are stepped exactly with the force held over each
%   step. options.teeth and options.stepsPerTooth set the length and resolution, options.damper
%   turns the damper on (dynamics must then come without it), options.react lets the detector change
%   the spindle speed, up to parameters.detector.maxChanges times, options.tapTest makes it aim for
%   the tool's own measured frequency instead of the chatter's, options.leaning, when given and
%   true, starts the tool already pushed aside by the mean force, which saves waiting for a soft
%   arm's sway to die out, and options.noise_mps2 is the accelerometer's noise. out.alarmTooth is
%   the tooth sample which the detector called chatter, or 0. out.share holds its measure for every
%   tooth, out.tip_m the tip's position across the feed once per tooth, and out.amplitude_m the
%   tip's swing over each tooth.
stepCount = options.stepsPerTooth;
teeth = parameters.tool.teeth;
stateCount = size(dynamics.A, 1);
damper = parameters.damper;
[entry, leave] = mill.model.engagement(parameters);
radialShare = parameters.cut.radialShare;
gain = depth_m * parameters.cut.tangential_Npm2;
B = dynamics.B;
C = dynamics.C;
% A force on the nose drives each mode in proportion to how much that mode moves the nose.
noseForce = dynamics.nose';
[Ad, Bd, step_s] = discretize(speed_rpm);
angles = 2 * pi * (0:teeth * stepCount - 1) / (teeth * stepCount);
engaged = angles >= entry & angles < leave;
x = zeros(stateCount, 1);
surface = zeros(stepCount, teeth);
if isfield(options, 'leaning') && options.leaning
    x = -dynamics.A \ (B * (depth_m * mill.model.meanForce(parameters)));
    for blade = 0:teeth - 1
        phi = angles((1:stepCount) + blade * stepCount);
        surface(:, blade + 1) = sin(phi)' * (C(1, :) * x) + cos(phi)' * (C(2, :) * x);
    end
end
window = parameters.detector.windowTeeth;
recent = zeros(stepCount, window);
out.alarmTooth = 0;
out.alarmAmplitude_m = nan;
out.changes = 0;
seen = 0;
[out.share, out.tip_m, out.amplitude_m, out.speed_rpm] = deal(zeros(options.teeth, 1));
high = zeros(2, 1);
actuator = zeros(2, 1);
delay = zeros(2, 0);
limited = 0;
speed = speed_rpm;
for tooth = 1:options.teeth
    [lowest, highest] = deal(inf, -inf);
    for k = 1:stepCount
        force = zeros(2, 1);
        for blade = 0:teeth - 1
            sample = k + blade * stepCount;
            if ~engaged(sample)
                continue
            end
            phi = angles(sample);
            sine = sin(phi);
            cosine = cos(phi);
            tip = C * x;
            outward = tip(1) * sine + tip(2) * cosine;
            chip = parameters.cut.feedPerTooth_m * sine + outward - surface(k, blade + 1);
            if chip > 0
                tangential = gain * chip;
                force = force + tangential * [-cosine - radialShare * sine;
                    sine - radialShare * cosine];
                surface(k, blade + 1) = outward;
            else
                surface(k, blade + 1) = surface(k, blade + 1) - ...
                    parameters.cut.feedPerTooth_m * sine;
            end
        end
        push = zeros(2, 1);
        noseSpeed = dynamics.nose * x;
        if options.damper
            high = high + (noseSpeed - high) * (1 - exp(-2 * pi * damper.highPass_Hz * step_s));
            wanted = max(-damper.maxForce_N, ...
                min(damper.maxForce_N, -damper.gain_Nspm * (noseSpeed - high)));
            limited = limited + any(abs(wanted) >= damper.maxForce_N);
            actuator = actuator + (wanted - actuator) * ...
                (1 - exp(-2 * pi * damper.bandwidth_Hz * step_s));
            delay = [delay, actuator]; %#ok<AGROW>
            push = delay(:, 1);
            if size(delay, 2) > damper.delay_s / step_s
                delay(:, 1) = [];
            end
        end
        x = Ad * x + Bd * [force; push];
        nextSpeed = dynamics.nose * x;
        reading = (nextSpeed(2) - noseSpeed(2)) / step_s + options.noise_mps2 * randn;
        recent(k, end) = reading;
        across = C(2, :) * x;
        lowest = min(lowest, across);
        highest = max(highest, across);
    end
    out.tip_m(tooth) = across;
    out.amplitude_m(tooth) = (highest - lowest) / 2;
    out.speed_rpm(tooth) = speed;
    seen = seen + 1;
    if seen >= window
        [share, strength, growing] = chatterShare(recent);
        out.share(tooth) = share;
        if growing && share > parameters.detector.threshold && ...
            strength > parameters.detector.minimumAcceleration_mps2
            if ~out.alarmTooth
                out.alarmTooth = tooth;
                out.alarmAmplitude_m = out.amplitude_m(tooth);
            end
            if options.react && out.changes < parameters.detector.maxChanges
                out.changes = out.changes + 1;
                seen = 0;
                frequency = chatterFrequency(recent, step_s, max(parameters.tool.frequency_Hz));
                if options.tapTest
                    aim = min(parameters.tool.frequency_Hz);
                else
                    aim = frequency;
                end
                speeds = 60 * aim ./ (teeth * (1:20));
                speeds = speeds(speeds >= parameters.detector.speedRange_rpm(1) & ...
                    speeds <= parameters.detector.speedRange_rpm(2) & ...
                    abs(speeds / speed - 1) > 0.01);
                speed = speeds(1);
                [Ad, Bd, step_s] = discretize(speed);
                recent(:) = 0;
                out.chatterFrequency_Hz = frequency;
            end
        end
    end
    recent = [recent(:, 2:end), zeros(stepCount, 1)];
end
out.finalSpeed_rpm = speed;
out.limitedShare = limited / (options.teeth * stepCount);
last = out.tip_m(end - round(options.teeth / 5) + 1:end);
before = out.tip_m(end - 2 * round(options.teeth / 5) + 1:end - round(options.teeth / 5));
late = max(last) - min(last);
out.stable = late < parameters.sim.settledShare * parameters.cut.feedPerTooth_m || ...
    (late < parameters.sim.decayingShare * parameters.cut.feedPerTooth_m && ...
    late < parameters.sim.decayRatio * (max(before) - min(before)));

    function [a, b, step] = discretize(rpm)
        step = 60 / (teeth * rpm) / stepCount;
        block = expm([dynamics.A, B, noseForce; zeros(4, stateCount + 4)] * step);
        a = block(1:stateCount, 1:stateCount);
        b = block(1:stateCount, stateCount + 1:end);
    end
end

function [share, strength, growing] = chatterShare(recent)
% Vibration that repeats with every tooth belongs to the cut. The rest is chatter, noise, or the
% cut's own start dying out, which is why it also has to be no weaker in the newer half of the
% window.
repeating = mean(recent, 2);
rest = recent - repeating;
total = mean(recent(:).^2);
strength = sqrt(mean(rest(:).^2));
share = mean(rest(:).^2) / max(total, eps);
half = floor(size(rest, 2) / 2);
growing = mean(mean(rest(:, half + 1:end).^2)) > 0.9 * mean(mean(rest(:, 1:half).^2));
end

function frequency = chatterFrequency(recent, step_s, highest)
rest = recent - mean(recent, 2);
rest = rest(:) .* (0.5 - 0.5 * cos(2 * pi * (1:numel(rest))' / numel(rest)));
count = 8 * numel(rest);
spectrum = abs(fft(rest, count));
axis_ = (0:count - 1)' / (count * step_s);
usable = axis_ > 100 & axis_ < 2 * highest;
[~, best] = max(spectrum .* usable);
frequency = axis_(best);
end
