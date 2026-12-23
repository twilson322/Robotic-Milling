function out = simulateCut(speed_rpm, depth_m, dynamics, p, options)
%SIMULATECUT One cut with any linear tool dynamics, the damper's force limit, and the chatter detector.
%   The chip is measured from the surface the last teeth left, as in mill.sim.simulateCuts, and the linear
%   dynamics are stepped exactly with the force held over each step.
%   options.teeth and options.stepsPerTooth set the length and resolution, options.damper turns the damper on
%   (dynamics must then come without it), options.react lets the detector change the spindle speed, up to
%   p.detector.maxChanges times,
%   options.tapTest makes it aim for the tool's own measured frequency instead of the chatter's,
%   options.leaning, when given and true, starts the tool already pushed aside by the mean force, which saves
%   waiting for a soft arm's sway to die out,
%   and options.noise_mps2 is the accelerometer's noise.
%   out.alarmTooth is the tooth at which the detector called chatter, or 0. out.share holds its measure for
%   every tooth, out.tip_m the tip's position across the feed once per tooth, and out.amplitude_m the
%   tip's swing over each tooth.
S = options.stepsPerTooth;
N = p.tool.teeth;
s = size(dynamics.A, 1);
c = p.damper;
[entry, leave] = mill.model.engagement(p);
kr = p.cut.radialShare;
gain = depth_m * p.cut.tangential_Npm2;
B = dynamics.B;
C = dynamics.C;
% A force on the nose drives each mode in proportion to how much that mode moves the nose.
noseForce = dynamics.nose';
[Ad, Bd, dt] = discretize(speed_rpm);
angles = 2 * pi * (0:N * S - 1) / (N * S);
engaged = angles >= entry & angles < leave;
x = zeros(s, 1);
surface = zeros(S, N);
if isfield(options, 'leaning') && options.leaning
    x = -dynamics.A \ (B * (depth_m * mill.model.meanForce(p)));
    for blade = 0:N - 1
        phi = angles((1:S) + blade * S);
        surface(:, blade + 1) = sin(phi)' * (C(1, :) * x) + cos(phi)' * (C(2, :) * x);
    end
end
window = p.detector.windowTeeth;
recent = zeros(S, window);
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
    for k = 1:S
        force = zeros(2, 1);
        for blade = 0:N - 1
            at = k + blade * S;
            if ~engaged(at)
                continue
            end
            phi = angles(at);
            si = sin(phi);
            co = cos(phi);
            tip = C * x;
            outward = tip(1) * si + tip(2) * co;
            chip = p.cut.feedPerTooth_m * si + outward - surface(k, blade + 1);
            if chip > 0
                tangential = gain * chip;
                force = force + tangential * [-co - kr * si; si - kr * co];
                surface(k, blade + 1) = outward;
            else
                surface(k, blade + 1) = surface(k, blade + 1) - p.cut.feedPerTooth_m * si;
            end
        end
        push = zeros(2, 1);
        noseSpeed = dynamics.nose * x;
        if options.damper
            high = high + (noseSpeed - high) * (1 - exp(-2 * pi * c.highPass_Hz * dt));
            wanted = max(-c.maxForce_N, min(c.maxForce_N, -c.gain_Nspm * (noseSpeed - high)));
            limited = limited + any(abs(wanted) >= c.maxForce_N);
            actuator = actuator + (wanted - actuator) * (1 - exp(-2 * pi * c.bandwidth_Hz * dt));
            delay = [delay, actuator]; %#ok<AGROW>
            push = delay(:, 1);
            if size(delay, 2) > c.delay_s / dt
                delay(:, 1) = [];
            end
        end
        x = Ad * x + Bd * [force; push];
        nextSpeed = dynamics.nose * x;
        reading = (nextSpeed(2) - noseSpeed(2)) / dt + options.noise_mps2 * randn;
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
        if growing && share > p.detector.threshold && strength > p.detector.minimumAcceleration_mps2
            if ~out.alarmTooth
                out.alarmTooth = tooth;
                out.alarmAmplitude_m = out.amplitude_m(tooth);
            end
            if options.react && out.changes < p.detector.maxChanges
                out.changes = out.changes + 1;
                seen = 0;
                frequency = chatterFrequency(recent, dt, max(p.tool.frequency_Hz));
                if options.tapTest
                    aim = min(p.tool.frequency_Hz);
                else
                    aim = frequency;
                end
                speeds = 60 * aim ./ (N * (1:20));
                speeds = speeds(speeds >= p.detector.speedRange_rpm(1) & speeds <= p.detector.speedRange_rpm(2) & abs(speeds / speed - 1) > 0.01);
                speed = speeds(1);
                [Ad, Bd, dt] = discretize(speed);
                recent(:) = 0;
                out.chatterFrequency_Hz = frequency;
            end
        end
    end
    recent = [recent(:, 2:end), zeros(S, 1)];
end
out.finalSpeed_rpm = speed;
out.limitedShare = limited / (options.teeth * S);
last = out.tip_m(end - round(options.teeth / 5) + 1:end);
before = out.tip_m(end - 2 * round(options.teeth / 5) + 1:end - round(options.teeth / 5));
late = max(last) - min(last);
out.stable = late < p.sim.settledShare * p.cut.feedPerTooth_m || (late < p.sim.decayingShare * p.cut.feedPerTooth_m && late < p.sim.decayRatio * (max(before) - min(before)));

    function [a, b, step] = discretize(rpm)
        step = 60 / (N * rpm) / S;
        block = expm([dynamics.A, B, noseForce; zeros(4, s + 4)] * step);
        a = block(1:s, 1:s);
        b = block(1:s, s + 1:end);
    end
end

function [share, strength, growing] = chatterShare(recent)
% Vibration that repeats with every tooth belongs to the cut. The rest is chatter, noise, or the cut's own
% start dying out, which is why it also has to be no weaker in the newer half of the window.
repeating = mean(recent, 2);
rest = recent - repeating;
total = mean(recent(:).^2);
strength = sqrt(mean(rest(:).^2));
share = mean(rest(:).^2) / max(total, eps);
half = floor(size(rest, 2) / 2);
growing = mean(mean(rest(:, half + 1:end).^2)) > 0.9 * mean(mean(rest(:, 1:half).^2));
end

function frequency = chatterFrequency(recent, dt, highest)
rest = recent - mean(recent, 2);
rest = rest(:) .* (0.5 - 0.5 * cos(2 * pi * (1:numel(rest))' / numel(rest)));
count = 8 * numel(rest);
spectrum = abs(fft(rest, count));
axis_ = (0:count - 1)' / (count * dt);
usable = axis_ > 100 & axis_ < 2 * highest;
[~, best] = max(spectrum .* usable);
frequency = axis_(best);
end
