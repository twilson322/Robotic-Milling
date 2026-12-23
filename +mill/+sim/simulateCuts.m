function out = simulateCuts(speeds_rpm, depths_m, parameters, record)
%SIMULATECUTS Time-domain simulation of many cuts at once, one per element of speeds_rpm and
%   depths_m. Each tooth cuts the chip left between its path and the surface left by the teeth
%   before it, and a tooth that has jumped out of the material cuts nothing until it returns to that
%   surface. Both modes are stepped exactly with the force held over the step. record (default
%   false) keeps every step's motion and force.
if nargin < 4
    record = false;
end
modal = mill.model.modalMatrices(parameters);
[entry, leave] = mill.model.engagement(parameters);
count = numel(speeds_rpm);
speeds = speeds_rpm(:);
gain = depths_m(:) * parameters.cut.tangential_Npm2;
stepCount = parameters.sim.stepsPerTooth;
step_s = 60 ./ (parameters.tool.teeth * speeds) / stepCount;
teeth = parameters.tool.teeth;
radialShare = parameters.cut.radialShare;

% Exact step of each mode with a constant force over the step.
step = cell(1, 2);
for axis = 1:2
    omega = sqrt(modal.stiffness(axis) / modal.mass(axis));
    zeta = parameters.tool.damping(axis);
    dampedFrequency_radps = omega * sqrt(1 - zeta^2);
    decay = exp(-zeta * omega * step_s);
    cosineTerm = cos(dampedFrequency_radps * step_s);
    sineTerm = sin(dampedFrequency_radps * step_s);
    step{axis}.xx = decay .* (cosineTerm + zeta * omega / dampedFrequency_radps * sineTerm);
    step{axis}.xv = decay .* sineTerm / dampedFrequency_radps;
    step{axis}.vx = -decay .* sineTerm * omega^2 / dampedFrequency_radps;
    step{axis}.vv = decay .* (cosineTerm - zeta * omega / dampedFrequency_radps * sineTerm);
    step{axis}.compliance = 1 / modal.stiffness(axis);
end

position = zeros(count, 2);
velocity = zeros(count, 2);
% The surface at each angle, one strip per step of a turn, stored as the tip's radial displacement
% when it was last cut. The next tooth reaches the same angle one tooth period later.
surface = zeros(count, stepCount, teeth);
samples = zeros(count, parameters.sim.toothPeriods);
if record
    out.x = zeros(stepCount * parameters.sim.toothPeriods, count);
    out.y = out.x;
    out.force = out.x;
    out.cutting = false(size(out.x));
end
entryStep = entry * teeth / (2 * pi) * stepCount;
leaveStep = leave * teeth / (2 * pi) * stepCount;
for period = 1:parameters.sim.toothPeriods
    for k = 0:stepCount - 1
        force = zeros(count, 2);
        engaged = false(count, 1);
        for tooth = 0:teeth - 1
            stepAngle = k + tooth * stepCount;
            if stepAngle < entryStep || stepAngle >= leaveStep
                continue
            end
            phi = 2 * pi * stepAngle / (teeth * stepCount);
            [sine, cosine] = deal(sin(phi), cos(phi));
            outward = position(:, 1) * sine + position(:, 2) * cosine;
            strip = surface(:, k + 1, tooth + 1);
            chip = parameters.cut.feedPerTooth_m * sine + outward - strip;
            cutting = chip > 0;
            tangential = gain .* max(chip, 0);
            force(:, 1) = force(:, 1) + tangential * (-cosine - radialShare * sine);
            force(:, 2) = force(:, 2) + tangential * (sine - radialShare * cosine);
            % A missed cut leaves the old surface, which the next tooth meets one feed further in.
            newStrip = outward;
            newStrip(~cutting) = strip(~cutting) - parameters.cut.feedPerTooth_m * sine;
            surface(:, k + 1, tooth + 1) = newStrip;
            engaged = engaged | cutting;
        end
        if record
            row = (period - 1) * stepCount + k + 1;
            out.x(row, :) = position(:, 1).';
            out.y(row, :) = position(:, 2).';
            out.force(row, :) = hypot(force(:, 1), force(:, 2)).';
            out.cutting(row, :) = engaged.';
        end
        for axis = 1:2
            rest = force(:, axis) * step{axis}.compliance;
            offset = position(:, axis) - rest;
            nextOffset = step{axis}.xx .* offset + step{axis}.xv .* velocity(:, axis);
            velocity(:, axis) = step{axis}.vx .* offset + step{axis}.vv .* velocity(:, axis);
            position(:, axis) = rest + nextOffset;
        end
    end
    samples(:, period) = position(:, 2);
end
window = floor(parameters.sim.toothPeriods / 5);
late = spread(samples(:, end - window + 1:end));
middle = spread(samples(:, end - 2 * window + 1:end - window));
out.stable = late < parameters.sim.settledShare * parameters.cut.feedPerTooth_m | ...
    (late < parameters.sim.decayingShare * parameters.cut.feedPerTooth_m & ...
    late < parameters.sim.decayRatio * middle);
out.spread_m = late;
out.samples = samples;
out.step_s = step_s;
end

function range = spread(values)
range = max(values, [], 2) - min(values, [], 2);
end
