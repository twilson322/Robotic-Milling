function r = mapStudy(p, depths_m)
%MAPSTUDY Stability of every speed and depth on the map by all three methods, how often they agree, how far
%   from the boundary they disagree, and the speeds with the deepest stable cut and most material removed.
if nargin < 2
    depths_m = p.map.depths_m;
end
speeds = p.map.speeds_rpm;
r.speeds_rpm = speeds;
r.depths_m = depths_m;
[n, d] = meshgrid(speeds, depths_m);
r.frequencyLimit_m = mill.stability.frequencyBoundary(speeds, p);
r.radius = zeros(size(n));
for k = 1:numel(n)
    r.radius(k) = mill.stability.semiDiscretization(n(k), d(k), p);
end
out = mill.sim.simulateCuts(n(:), d(:), p);
r.simulated = reshape(out.stable, size(n));
r.semi = r.radius < 1;
r.frequency = d < repmat(r.frequencyLimit_m, numel(depths_m), 1);
r.semiAgainstSimulated = mean(r.semi(:) == r.simulated(:));
r.frequencyAgainstSimulated = mean(r.frequency(:) == r.simulated(:));
r.allAgree = mean(r.semi(:) == r.simulated(:) & r.frequency(:) == r.simulated(:));
r.semiLimit_m = boundary(r.semi, depths_m);
r.simulatedLimit_m = boundary(r.simulated, depths_m);
r.largestOffset_steps = max(abs(r.semiLimit_m - r.simulatedLimit_m)) / (depths_m(2) - depths_m(1));
r.removal_m3ps = r.semiLimit_m * p.cut.immersion * p.tool.diameter_m * p.cut.feedPerTooth_m * p.tool.teeth .* speeds / 60;
[r.deepest_m, best] = max(r.semiLimit_m);
r.deepestSpeed_rpm = speeds(best);
[r.shallowest_m, worst] = min(r.semiLimit_m);
r.shallowestSpeed_rpm = speeds(worst);
[r.bestRemoval_m3ps, at] = max(r.removal_m3ps);
r.bestRemovalSpeed_rpm = speeds(at);
end

function limit = boundary(stable, depths_m)
% Deepest cut below which every shallower one is stable too.
limit = zeros(1, size(stable, 2));
for k = 1:numel(limit)
    first = find(~stable(:, k), 1);
    if isempty(first)
        limit(k) = depths_m(end);
    elseif first > 1
        limit(k) = depths_m(first - 1);
    end
end
end
