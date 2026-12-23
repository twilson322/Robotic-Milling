function study = placementStudy(parameters, posture)
%PLACEMENTSTUDY The same contour somewhere else in front of the arm, cut in the turn the chosen plan
%uses most.
pathParameters = parameters.path;
turn = pathParameters.turns_rad(mode(posture.plans(3).turn));
study.reach_m = pathParameters.placementReach_m;
study.height_m = pathParameters.placementHeight_m;
study.depth_m = nan(numel(study.reach_m), numel(study.height_m));
for reachIndex = 1:numel(study.reach_m)
    for heightIndex = 1:numel(study.height_m)
        variant = parameters;
        variant.path.center_m = [study.reach_m(reachIndex), pathParameters.center_m(2), ...
            study.height_m(heightIndex)];
        study.depth_m(reachIndex, heightIndex) = wholeContour(variant, turn);
    end
    fprintf('part %.2f m away\n', study.reach_m(reachIndex));
end
end

function depth_m = wholeContour(parameters, turn)
pathParameters = parameters.path;
[points, feeds] = mill.robot.contour(parameters);
depths = inf(1, numel(pathParameters.placementSpeeds_rpm));
joints = [];
for pointIndex = 1:size(points, 1)
    [joints, reached] = mill.robot.reach(points(pointIndex, :), turn, parameters, joints);
    if ~reached
        depth_m = nan;
        return
    end
    dynamics = mill.robot.toolDynamics(joints, feeds(pointIndex), parameters);
    limits = arrayfun(@(speed) mill.stability.deepestStable(speed, dynamics, parameters, ...
        pathParameters.depthCeiling_m), pathParameters.placementSpeeds_rpm);
    depths = min(depths, ...
        min(parameters.study.depthMargin * limits, ...
        pathParameters.shiftLimit_m / mill.robot.pushOff(dynamics, parameters)));
end
depth_m = max(depths);
end
