function out = simulateCuts(speeds_rpm, depths_m, p, record)
%SIMULATECUTS Time-domain simulation of many cuts at once, one per element of speeds_rpm and depths_m. Each
%   tooth cuts the chip left between its path and the surface left by the teeth before it, and a tooth that
%   has jumped out of the material cuts nothing until it returns to that surface. Both modes are stepped
%   exactly with the force held over the step. record (default false) keeps every step's motion and force.
if nargin < 4
    record = false;
end
m = mill.model.modalMatrices(p);
[entry, leave] = mill.model.engagement(p);
count = numel(speeds_rpm);
speeds = speeds_rpm(:);
gain = depths_m(:) * p.cut.tangential_Npm2;
S = p.sim.stepsPerTooth;
dt = 60 ./ (p.tool.teeth * speeds) / S;
teeth = p.tool.teeth;
kr = p.cut.radialShare;

% Exact step of each mode with a constant force over the step.
step = cell(1, 2);
for axis = 1:2
    w = sqrt(m.stiffness(axis) / m.mass(axis));
    zeta = p.tool.damping(axis);
    wd = w * sqrt(1 - zeta^2);
    e = exp(-zeta * w * dt);
    c = cos(wd * dt);
    s = sin(wd * dt);
    step{axis}.xx = e .* (c + zeta * w / wd * s);
    step{axis}.xv = e .* s / wd;
    step{axis}.vx = -e .* s * w^2 / wd;
    step{axis}.vv = e .* (c - zeta * w / wd * s);
    step{axis}.compliance = 1 / m.stiffness(axis);
end

x = zeros(count, 2);
v = zeros(count, 2);
% The surface at each angle, one strip per step of a turn, stored as the tip's radial displacement when it was
% last cut. The next tooth reaches the same angle one tooth period later.
surface = zeros(count, S, teeth);
samples = zeros(count, p.sim.toothPeriods);
if record
    out.x = zeros(S * p.sim.toothPeriods, count);
    out.y = out.x;
    out.force = out.x;
    out.cutting = false(size(out.x));
end
entryStep = entry * teeth / (2 * pi) * S;
leaveStep = leave * teeth / (2 * pi) * S;
for period = 1:p.sim.toothPeriods
    for k = 0:S - 1
        force = zeros(count, 2);
        engaged = false(count, 1);
        for tooth = 0:teeth - 1
            stepAngle = k + tooth * S;
            if stepAngle < entryStep || stepAngle >= leaveStep
                continue
            end
            phi = 2 * pi * stepAngle / (teeth * S);
            [si, co] = deal(sin(phi), cos(phi));
            outward = x(:, 1) * si + x(:, 2) * co;
            strip = surface(:, k + 1, tooth + 1);
            chip = p.cut.feedPerTooth_m * si + outward - strip;
            cutting = chip > 0;
            tangential = gain .* max(chip, 0);
            force(:, 1) = force(:, 1) + tangential * (-co - kr * si);
            force(:, 2) = force(:, 2) + tangential * (si - kr * co);
            % A missed cut leaves the old surface, which the next tooth meets one feed further in.
            newStrip = outward;
            newStrip(~cutting) = strip(~cutting) - p.cut.feedPerTooth_m * si;
            surface(:, k + 1, tooth + 1) = newStrip;
            engaged = engaged | cutting;
        end
        if record
            row = (period - 1) * S + k + 1;
            out.x(row, :) = x(:, 1).';
            out.y(row, :) = x(:, 2).';
            out.force(row, :) = hypot(force(:, 1), force(:, 2)).';
            out.cutting(row, :) = engaged.';
        end
        for axis = 1:2
            rest = force(:, axis) * step{axis}.compliance;
            offset = x(:, axis) - rest;
            nextOffset = step{axis}.xx .* offset + step{axis}.xv .* v(:, axis);
            v(:, axis) = step{axis}.vx .* offset + step{axis}.vv .* v(:, axis);
            x(:, axis) = rest + nextOffset;
        end
    end
    samples(:, period) = x(:, 2);
end
window = floor(p.sim.toothPeriods / 5);
late = spread(samples(:, end - window + 1:end));
middle = spread(samples(:, end - 2 * window + 1:end - window));
out.stable = late < p.sim.settledShare * p.cut.feedPerTooth_m | (late < p.sim.decayingShare * p.cut.feedPerTooth_m & late < p.sim.decayRatio * middle);
out.spread_m = late;
out.samples = samples;
out.step_s = dt;
end

function s = spread(values)
s = max(values, [], 2) - min(values, [], 2);
end
