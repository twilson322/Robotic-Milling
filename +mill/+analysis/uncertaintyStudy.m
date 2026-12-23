function study = uncertaintyStudy(parameters, posture)
%UNCERTAINTYSTUDY The chosen contour plan on arms and tools that differ from the model: how many of
%   parameters.uncertain.draws random machines mill the whole contour without chatter, against the
%   depth as a share of the planned one. Each machine is checked at the contour's four most critical
%   points.
uncertain = parameters.uncertain;
randn('state', 9); %#ok<RAND>
chosen = posture.plans(3);
limits = arrayfun(@(n) posture.stable_m(n, chosen.turn(n), ...
    find(parameters.path.speeds_rpm == chosen.speed_rpm)), 1:numel(chosen.turn));
[~, order] = sort(limits);
critical = order(1:4);
study.parameters = parameters;
study.shares = uncertain.shares;
study.critical = critical;
study.stable = false(uncertain.draws, numel(uncertain.shares));
for drawIndex = 1:uncertain.draws
    variant = parameters;
    variant.robot.jointStiffness_Nmprad = parameters.robot.jointStiffness_Nmprad .* ...
        max(0.3, 1 + uncertain.jointStiffnessSd * randn(1, 6));
    variant.robot.modalDamping = parameters.robot.modalDamping * ...
        max(0.3, 1 + uncertain.dampingSd * randn);
    factor = max(0.5, 1 + uncertain.toolStiffnessSd * randn(1, 2));
    variant.tool.stiffness_Npm = parameters.tool.stiffness_Npm .* factor;
    variant.tool.frequency_Hz = parameters.tool.frequency_Hz .* sqrt(factor);
    variant.tool.damping = parameters.tool.damping .* ...
        max(0.3, 1 + uncertain.dampingSd * randn(1, 2));
    variant.cut.tangential_Npm2 = parameters.cut.tangential_Npm2 * ...
        max(0.5, 1 + uncertain.cutSd * randn);
    for shareIndex = 1:numel(uncertain.shares)
        quiet = true;
        for n = critical
            dynamics = mill.robot.toolDynamics(posture.joints_rad(:, n, chosen.turn(n)), ...
                posture.feedAngle_rad(n), variant);
            if mill.stability.growthPerTooth(chosen.speed_rpm, ...
                uncertain.shares(shareIndex) * chosen.depth_m, dynamics, variant) >= 1
                quiet = false;
                break
            end
        end
        study.stable(drawIndex, shareIndex) = quiet;
    end
end
study.shareQuiet = mean(study.stable, 1);
end
