function radius = semiDiscretization(speed_rpm, depth_m, parameters, intervals)
%SEMIDISCRETIZATION Largest factor by which a small vibration changes over one tooth period, below 1
%   for a stable cut. The tooth period is split into intervals. In each one the cutting direction is
%   averaged and the delayed position is interpolated linearly, and the motion is then solved
%   exactly.
modal = mill.model.modalMatrices(parameters);
period = 60 / (parameters.tool.teeth * speed_rpm);
if nargin < 4
    intervals = max(parameters.semi.minimumIntervals, ...
        ceil(parameters.semi.intervalsPerVibration * max(parameters.tool.frequency_Hz) * period));
end
step_s = period / intervals;
n = 4 + 2 * intervals;
map = eye(n);
gain = depth_m * parameters.cut.tangential_Npm2;
inverseMass = diag(1 ./ modal.mass);
free = [zeros(2), eye(2); -diag(modal.stiffness ./ modal.mass), -diag(modal.damping ./ modal.mass)];
for k = 1:intervals
    average = averageOver((k - 1) * step_s, step_s, speed_rpm, parameters);
    coupling = gain * inverseMass * average;
    system = free;
    system(3:4, 1:2) = system(3:4, 1:2) + coupling;
    % Augmented with the delayed position and its slope, which drive the interval.
    drive = [zeros(2); -coupling];
    big = expm([system, drive, zeros(4, 2); zeros(2, 6), eye(2); zeros(2, 8)] * step_s);
    fromState = big(1:4, 1:4);
    fromValue = big(1:4, 5:6);
    fromSlope = big(1:4, 7:8);
    % History holds positions at t, t-step_s, ..., so the delayed start and end are its last two
    % entries.
    oldest = map(n - 1:n, :);
    if intervals > 1
        next = map(n - 3:n - 2, :);
    else
        next = map(1:2, :);
    end
    state = fromState * map(1:4, :) + fromValue * oldest + fromSlope * (next - oldest) / step_s;
    map = [state; map(1:2, :); map(5:n - 2, :)];
end
radius = max(abs(eig(map)));
end

function A = averageOver(start, step_s, speed_rpm, parameters)
points = 6;
spindle_radps = 2 * pi * speed_rpm / 60;
A = zeros(2);
for k = 1:points
    A = A + mill.model.directionMatrix(spindle_radps * (start + (k - 0.5) / points * step_s), ...
        parameters) / points;
end
end
