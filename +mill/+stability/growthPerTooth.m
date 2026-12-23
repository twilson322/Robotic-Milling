function radius = growthPerTooth(speed_rpm, depth_m, dynamics, parameters)
%GROWTHPERTOOTH Semi-discretization for any linear tool dynamics: the largest factor by which a
%   small vibration changes over one tooth period, below 1 for a stable cut. Same scheme as
%   mill.stability.semiDiscretization, with the tip's position as the output of dynamics.
period = 60 / (parameters.tool.teeth * speed_rpm);
intervals = max(parameters.semi.minimumIntervals, ...
    ceil(parameters.semi.intervalsPerVibration * max(parameters.tool.frequency_Hz) * period));
step_s = period / intervals;
stateCount = size(dynamics.A, 1);
n = stateCount + 2 * intervals;
map = eye(n);
gain = depth_m * parameters.cut.tangential_Npm2;
B = dynamics.B;
C = dynamics.C;
free = [];
for k = 1:intervals
    average = averageOver((k - 1) * step_s, step_s, speed_rpm, parameters);
    if any(average(:)) || isempty(free)
        system = dynamics.A + gain * B * average * C;
        big = expm([system, -gain * B * average, zeros(stateCount, 2);
            zeros(2, stateCount + 2), eye(2);
            zeros(2, stateCount + 4)] * step_s);
        if ~any(average(:))
            free = big;
        end
    else
        big = free;
    end
    oldest = map(n - 1:n, :);
    next = map(n - 3:n - 2, :);
    state = big(1:stateCount, 1:stateCount) * map(1:stateCount, :) + ...
        big(1:stateCount, stateCount + (1:2)) * oldest + big(1:stateCount, stateCount + (3:4)) * ...
        (next - oldest) / step_s;
    % History holds the tip's position at t - step_s, t - 2 step_s, ..., so the newest entry is
    % where it is now.
    map = [state; C * map(1:stateCount, :); map(stateCount + 1:n - 2, :)];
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
