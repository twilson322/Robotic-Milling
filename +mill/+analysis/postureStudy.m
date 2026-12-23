function study = postureStudy(parameters)
%POSTURESTUDY Milling a closed contour with the arm: the deepest cut at every point of it, for every
%   turn of the arm about the spindle and every spindle speed. The depth is limited by chatter, with
%   the safety share parameters.study.depthMargin, and by how far the mean cutting force pushes the
%   tool off the wall. Three plans are compared, each cutting the whole contour at one depth and
%   speed: the arm in one fixed turn at a plain speed, the same at its best speed, and the turn
%   chosen at every point, changing by at most parameters.path.turnChange_rad between points.
pathParameters = parameters.path;
[points, feeds] = mill.robot.contour(parameters);
turns = pathParameters.turns_rad;
[pointCount, turnCount, speedCount] = deal(size(points, 1), numel(turns), ...
    numel(pathParameters.speeds_rpm));
study.parameters = parameters;
study.points_m = points;
study.feedAngle_rad = feeds;
study.stable_m = zeros(pointCount, turnCount, speedCount);
study.shift_mpm = zeros(pointCount, turnCount);
study.compliance = zeros(pointCount, turnCount);
joints = zeros(6, pointCount, turnCount);
for pointIndex = 1:pointCount
    start = [];
    for turnIndex = [ceil(turnCount / 2):turnCount, ceil(turnCount / 2) - 1:-1:1]
        if turnIndex == ceil(turnCount / 2) - 1
            start = joints(:, pointIndex, ceil(turnCount / 2));
        end
        [posture, reached] = mill.robot.reach(points(pointIndex, :), turns(turnIndex), ...
            parameters, start);
        if ~reached
            error('mill:unreachable', 'point %d cannot be reached with turn %.0f degrees', ...
                pointIndex, turns(turnIndex) * 180 / pi);
        end
        start = posture;
        joints(:, pointIndex, turnIndex) = posture;
        dynamics = mill.robot.toolDynamics(posture, feeds(pointIndex), parameters);
        study.shift_mpm(pointIndex, turnIndex) = mill.robot.pushOff(dynamics, parameters);
        for speedIndex = 1:speedCount
            depth = mill.stability.deepestStable(pathParameters.speeds_rpm(speedIndex), ...
                dynamics, parameters, pathParameters.depthCeiling_m);
            study.stable_m(pointIndex, turnIndex, speedIndex) = depth;
        end
    end
    fprintf('point %2d of %d\n', pointIndex, pointCount);
end
study.joints_rad = joints;
allowed = min(parameters.study.depthMargin * study.stable_m, ...
    repmat(pathParameters.shiftLimit_m ./ study.shift_mpm, [1, 1, speedCount]));
study.allowed_m = allowed;

middle = find(abs(turns) < 1e-9);
[~, plain] = min(abs(pathParameters.speeds_rpm - pathParameters.plainSpeed_rpm));
wall = squeeze(min(allowed(:, middle, :), [], 1));
study.plans(1) = plan('One posture, plain speed', plain, middle * ones(1, pointCount), ...
    wall(plain), pathParameters);
[depth, best] = max(wall);
study.plans(2) = plan('One posture, best speed', best, middle * ones(1, pointCount), depth, ...
    pathParameters);
fixed = squeeze(min(allowed, [], 1));
[study.bestFixedDepth_m, where] = max(fixed(:));
[study.bestFixedTurn, study.bestFixedSpeed] = ind2sub(size(fixed), where);
reachDepth = 0;
for speedIndex = 1:speedCount
    [depth, path] = widestPath(allowed(:, :, speedIndex), ...
        round(pathParameters.turnChange_rad / (turns(2) - turns(1))));
    if depth > reachDepth
        reachDepth = depth;
        study.plans(3) = plan('Posture chosen along the way', speedIndex, path, depth, ...
            pathParameters);
    end
end
% Check the chosen plan in the time domain at every point, at its depth and above the chatter limit.
options = struct('leaning', true, 'teeth', parameters.path.checkTeeth, 'stepsPerTooth', 120, ...
    'damper', false, 'react', false, 'tapTest', false, 'noise_mps2', 0);
chosen = study.plans(3);
for pointIndex = 1:pointCount
    dynamics = mill.robot.toolDynamics(joints(:, pointIndex, chosen.turn(pointIndex)), ...
        feeds(pointIndex), parameters);
    run = mill.sim.simulateCut(chosen.speed_rpm, chosen.depth_m, dynamics, parameters, options);
    study.checkStable(pointIndex) = run.stable;
    limit = mill.stability.deepestStable(chosen.speed_rpm, dynamics, parameters, ...
        pathParameters.depthCeiling_m);
    run = mill.sim.simulateCut(chosen.speed_rpm, 1.25 * limit, dynamics, parameters, options);
    study.checkBeyond(pointIndex) = run.stable;
end
end

function summary = plan(name, speed, turn, depth, contour)
summary = struct('name', name, 'speed_rpm', contour.speeds_rpm(speed), 'turn', turn(:)', ...
    'depth_m', depth);
end

function [depth, path] = widestPath(allowed, reach)
% The path through the turns whose smallest allowed depth is largest, closing on itself is not
% required.
[pointCount, turnCount] = size(allowed);
value = allowed(1, :);
from = zeros(pointCount, turnCount);
for pointIndex = 2:pointCount
    next = zeros(1, turnCount);
    for turnIndex = 1:turnCount
        near = max(1, turnIndex - reach):min(turnCount, turnIndex + reach);
        [best, nearIndex] = max(value(near));
        next(turnIndex) = min(best, allowed(pointIndex, turnIndex));
        from(pointIndex, turnIndex) = near(nearIndex);
    end
    value = next;
end
[depth, turnIndex] = max(value);
path = zeros(1, pointCount);
for pointIndex = pointCount:-1:1
    path(pointIndex) = turnIndex;
    if pointIndex > 1
        turnIndex = from(pointIndex, turnIndex);
    end
end
end
