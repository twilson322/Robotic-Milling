function study = postureStudy(p)
%POSTURESTUDY Milling a closed contour with the arm: the deepest cut at every point of it, for every turn of
%   the arm about the spindle and every spindle speed. The depth is limited by chatter, with the safety
%   share p.study.depthMargin, and by how far the mean cutting force pushes the tool off the wall.
%   Three plans are compared, each cutting the whole contour at one depth and speed: the arm in one fixed
%   turn at a plain speed, the same at its best speed, and the turn chosen at every point, changing by at most
%   p.path.turnChange_rad between points.
c = p.path;
[points, feeds] = mill.robot.contour(p);
turns = c.turns_rad;
[N, T, V] = deal(size(points, 1), numel(turns), numel(c.speeds_rpm));
study.parameters = p;
study.points_m = points;
study.feedAngle_rad = feeds;
study.stable_m = zeros(N, T, V);
study.shift_mpm = zeros(N, T);
study.compliance = zeros(N, T);
joints = zeros(6, N, T);
for n = 1:N
    start = [];
    for t = [ceil(T / 2):T, ceil(T / 2) - 1:-1:1]
        if t == ceil(T / 2) - 1
            start = joints(:, n, ceil(T / 2));
        end
        [q, ok] = mill.robot.reach(points(n, :), turns(t), p, start);
        if ~ok
            error('mill:unreachable', 'point %d cannot be reached with turn %.0f degrees', n, turns(t) * 180 / pi);
        end
        start = q;
        joints(:, n, t) = q;
        dynamics = mill.robot.toolDynamics(q, feeds(n), p);
        study.shift_mpm(n, t) = mill.robot.pushOff(dynamics, p);
        for v = 1:V
            study.stable_m(n, t, v) = mill.stability.deepestStable(c.speeds_rpm(v), dynamics, p, c.depthCeiling_m);
        end
    end
    fprintf('point %2d of %d\n', n, N);
end
study.joints_rad = joints;
allowed = min(p.study.depthMargin * study.stable_m, repmat(c.shiftLimit_m ./ study.shift_mpm, [1, 1, V]));
study.allowed_m = allowed;

middle = find(abs(turns) < 1e-9);
[~, plain] = min(abs(c.speeds_rpm - c.plainSpeed_rpm));
wall = squeeze(min(allowed(:, middle, :), [], 1));
study.plans(1) = plan('One posture, plain speed', plain, middle * ones(1, N), wall(plain), c);
[depth, best] = max(wall);
study.plans(2) = plan('One posture, best speed', best, middle * ones(1, N), depth, c);
fixed = squeeze(min(allowed, [], 1));
[study.bestFixedDepth_m, where] = max(fixed(:));
[study.bestFixedTurn, study.bestFixedSpeed] = ind2sub(size(fixed), where);
reachDepth = 0;
for v = 1:V
    [depth, path] = widestPath(allowed(:, :, v), round(c.turnChange_rad / (turns(2) - turns(1))));
    if depth > reachDepth
        reachDepth = depth;
        study.plans(3) = plan('Posture chosen along the way', v, path, depth, c);
    end
end
% Check the chosen plan in the time domain at every point, at its depth and above the chatter limit.
options = struct('leaning', true, 'teeth', p.path.checkTeeth, 'stepsPerTooth', 120, 'damper', false, 'react', false, 'tapTest', false, 'noise_mps2', 0);
chosen = study.plans(3);
for n = 1:N
    dynamics = mill.robot.toolDynamics(joints(:, n, chosen.turn(n)), feeds(n), p);
    run = mill.sim.simulateCut(chosen.speed_rpm, chosen.depth_m, dynamics, p, options);
    study.checkStable(n) = run.stable;
    limit = mill.stability.deepestStable(chosen.speed_rpm, dynamics, p, c.depthCeiling_m);
    run = mill.sim.simulateCut(chosen.speed_rpm, 1.25 * limit, dynamics, p, options);
    study.checkBeyond(n) = run.stable;
end
end

function s = plan(name, speed, turn, depth, c)
s = struct('name', name, 'speed_rpm', c.speeds_rpm(speed), 'turn', turn(:)', 'depth_m', depth);
end

function [depth, path] = widestPath(allowed, reach)
% The path through the turns whose smallest allowed depth is largest, closing on itself is not required.
[N, T] = size(allowed);
value = allowed(1, :);
from = zeros(N, T);
for n = 2:N
    next = zeros(1, T);
    for t = 1:T
        near = max(1, t - reach):min(T, t + reach);
        [best, k] = max(value(near));
        next(t) = min(best, allowed(n, t));
        from(n, t) = near(k);
    end
    value = next;
end
[depth, t] = max(value);
path = zeros(1, N);
for n = N:-1:1
    path(n) = t;
    if n > 1
        t = from(n, t);
    end
end
end
