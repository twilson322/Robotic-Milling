function study = uncertaintyStudy(p, posture)
%UNCERTAINTYSTUDY The chosen contour plan on arms and tools that differ from the model: how many of
%   p.uncertain.draws random machines mill the whole contour without chatter, against the depth as a share
%   of the planned one. Each machine is checked at the contour's four most critical points.
u = p.uncertain;
randn('state', 9); %#ok<RAND>
chosen = posture.plans(3);
limits = arrayfun(@(n) posture.stable_m(n, chosen.turn(n), find(p.path.speeds_rpm == chosen.speed_rpm)), 1:numel(chosen.turn));
[~, order] = sort(limits);
critical = order(1:4);
study.parameters = p;
study.shares = u.shares;
study.critical = critical;
study.stable = false(u.draws, numel(u.shares));
for k = 1:u.draws
    q = p;
    q.robot.jointStiffness_Nmprad = p.robot.jointStiffness_Nmprad .* max(0.3, 1 + u.jointStiffnessSd * randn(1, 6));
    q.robot.modalDamping = p.robot.modalDamping * max(0.3, 1 + u.dampingSd * randn);
    factor = max(0.5, 1 + u.toolStiffnessSd * randn(1, 2));
    q.tool.stiffness_Npm = p.tool.stiffness_Npm .* factor;
    q.tool.frequency_Hz = p.tool.frequency_Hz .* sqrt(factor);
    q.tool.damping = p.tool.damping .* max(0.3, 1 + u.dampingSd * randn(1, 2));
    q.cut.tangential_Npm2 = p.cut.tangential_Npm2 * max(0.5, 1 + u.cutSd * randn);
    for s = 1:numel(u.shares)
        quiet = true;
        for n = critical
            dynamics = mill.robot.toolDynamics(posture.joints_rad(:, n, chosen.turn(n)), posture.feedAngle_rad(n), q);
            if mill.stability.growthPerTooth(chosen.speed_rpm, u.shares(s) * chosen.depth_m, dynamics, q) >= 1
                quiet = false;
                break
            end
        end
        study.stable(k, s) = quiet;
    end
end
study.shareQuiet = mean(study.stable, 1);
end
