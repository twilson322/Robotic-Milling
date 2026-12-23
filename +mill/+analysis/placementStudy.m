function study = placementStudy(p, posture)
%PLACEMENTSTUDY The same contour somewhere else in front of the arm, cut in the turn the chosen plan uses most.
c = p.path;
turn = c.turns_rad(mode(posture.plans(3).turn));
study.reach_m = c.placementReach_m;
study.height_m = c.placementHeight_m;
study.depth_m = nan(numel(study.reach_m), numel(study.height_m));
for a = 1:numel(study.reach_m)
    for b = 1:numel(study.height_m)
        q = p;
        q.path.center_m = [study.reach_m(a), c.center_m(2), study.height_m(b)];
        study.depth_m(a, b) = wholeContour(q, turn);
    end
    fprintf('part %.2f m away\n', study.reach_m(a));
end
end

function depth_m = wholeContour(p, turn)
c = p.path;
[points, feeds] = mill.robot.contour(p);
depths = inf(1, numel(c.placementSpeeds_rpm));
joints = [];
for n = 1:size(points, 1)
    [joints, ok] = mill.robot.reach(points(n, :), turn, p, joints);
    if ~ok
        depth_m = nan;
        return
    end
    dynamics = mill.robot.toolDynamics(joints, feeds(n), p);
    limits = arrayfun(@(speed) mill.stability.deepestStable(speed, dynamics, p, c.depthCeiling_m), c.placementSpeeds_rpm);
    depths = min(depths, min(p.study.depthMargin * limits, c.shiftLimit_m / mill.robot.pushOff(dynamics, p)));
end
depth_m = max(depths);
end
