function depth_m = deepestStable(speed_rpm, dynamics, parameters, ceiling_m)
%DEEPESTSTABLE Largest depth (m) below which every depth is stable, up to ceiling_m. Depths are
%   first stepped through coarsely, because stability can return above an unstable depth, and then
%   bisected.
steps = linspace(0, ceiling_m, 9);
low = 0;
high = ceiling_m;
found = false;
for depth = steps(2:end)
    if mill.stability.growthPerTooth(speed_rpm, depth, dynamics, parameters) >= 1
        high = depth;
        found = true;
        break
    end
    low = depth;
end
if found
    for pass = 1:5
        middle = (low + high) / 2;
        if mill.stability.growthPerTooth(speed_rpm, middle, dynamics, parameters) >= 1
            high = middle;
        else
            low = middle;
        end
    end
end
depth_m = low;
end
