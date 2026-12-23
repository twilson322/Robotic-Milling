function radius = growthPerTooth(speed_rpm, depth_m, dynamics, p)
%GROWTHPERTOOTH Semi-discretization for any linear tool dynamics: the largest factor by which a small
%   vibration changes over one tooth period, below 1 for a stable cut. Same scheme as
%   mill.stability.semiDiscretization, with the tip's position as the output of dynamics.
period = 60 / (p.tool.teeth * speed_rpm);
intervals = max(p.semi.minimumIntervals, ceil(p.semi.intervalsPerVibration * max(p.tool.frequency_Hz) * period));
dt = period / intervals;
s = size(dynamics.A, 1);
n = s + 2 * intervals;
map = eye(n);
gain = depth_m * p.cut.tangential_Npm2;
B = dynamics.B;
C = dynamics.C;
free = [];
for k = 1:intervals
    average = averageOver((k - 1) * dt, dt, speed_rpm, p);
    if any(average(:)) || isempty(free)
        system = dynamics.A + gain * B * average * C;
        big = expm([system, -gain * B * average, zeros(s, 2); zeros(2, s + 2), eye(2); zeros(2, s + 4)] * dt);
        if ~any(average(:))
            free = big;
        end
    else
        big = free;
    end
    oldest = map(n - 1:n, :);
    next = map(n - 3:n - 2, :);
    state = big(1:s, 1:s) * map(1:s, :) + big(1:s, s + (1:2)) * oldest + big(1:s, s + (3:4)) * (next - oldest) / dt;
    % History holds the tip's position at t - dt, t - 2 dt, ..., so the newest entry is where it is now.
    map = [state; C * map(1:s, :); map(s + 1:n - 2, :)];
end
radius = max(abs(eig(map)));
end

function A = averageOver(start, dt, speed_rpm, p)
points = 6;
w = 2 * pi * speed_rpm / 60;
A = zeros(2);
for k = 1:points
    A = A + mill.model.directionMatrix(w * (start + (k - 0.5) / points * dt), p) / points;
end
end
