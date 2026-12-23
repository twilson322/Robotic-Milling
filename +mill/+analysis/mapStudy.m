function result = mapStudy(parameters, depths_m)
%MAPSTUDY Stability of every speed and depth on the map by all three methods, how often they agree,
%   how far from the boundary they disagree, and the speeds with the deepest stable cut and most
%   material removed.
if nargin < 2
    depths_m = parameters.map.depths_m;
end
speeds = parameters.map.speeds_rpm;
result.speeds_rpm = speeds;
result.depths_m = depths_m;
[speedGrid, depthGrid] = meshgrid(speeds, depths_m);
result.frequencyLimit_m = mill.stability.frequencyBoundary(speeds, parameters);
result.radius = zeros(size(speedGrid));
for pointIndex = 1:numel(speedGrid)
    result.radius(pointIndex) = mill.stability.semiDiscretization(speedGrid(pointIndex), ...
        depthGrid(pointIndex), parameters);
end
out = mill.sim.simulateCuts(speedGrid(:), depthGrid(:), parameters);
result.simulated = reshape(out.stable, size(speedGrid));
result.semi = result.radius < 1;
result.frequency = depthGrid < repmat(result.frequencyLimit_m, numel(depths_m), 1);
result.semiAgainstSimulated = mean(result.semi(:) == result.simulated(:));
result.frequencyAgainstSimulated = mean(result.frequency(:) == result.simulated(:));
result.allAgree = mean(result.semi(:) == result.simulated(:) & ...
    result.frequency(:) == result.simulated(:));
result.semiLimit_m = boundary(result.semi, depths_m);
result.simulatedLimit_m = boundary(result.simulated, depths_m);
result.largestOffset_steps = max(abs(result.semiLimit_m - result.simulatedLimit_m)) / ...
    (depths_m(2) - depths_m(1));
result.removal_m3ps = result.semiLimit_m * parameters.cut.immersion * ...
    parameters.tool.diameter_m * parameters.cut.feedPerTooth_m * parameters.tool.teeth .* ...
    speeds / 60;
[result.deepest_m, best] = max(result.semiLimit_m);
result.deepestSpeed_rpm = speeds(best);
[result.shallowest_m, worst] = min(result.semiLimit_m);
result.shallowestSpeed_rpm = speeds(worst);
[result.bestRemoval_m3ps, bestIndex] = max(result.removal_m3ps);
result.bestRemovalSpeed_rpm = speeds(bestIndex);
end

function limit = boundary(stable, depths_m)
% Deepest cut below which every shallower one is stable too.
limit = zeros(1, size(stable, 2));
for pointIndex = 1:numel(limit)
    first = find(~stable(:, pointIndex), 1);
    if isempty(first)
        limit(pointIndex) = depths_m(end);
    elseif first > 1
        limit(pointIndex) = depths_m(first - 1);
    end
end
end
