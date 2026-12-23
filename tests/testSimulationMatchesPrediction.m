function testSimulationMatchesPrediction()
% Cuts 15 percent below and above the semi-discretization's limit are stable and unstable in the
% simulation.
parameters = mill.defaultParameters();
speeds = [5000, 9200, 12000, 15000];
limits = zeros(size(speeds));
for speedIndex = 1:numel(speeds)
    low = 0;
    high = 0.01;
    while high - low > 1e-6
        middle = (low + high) / 2;
        if mill.stability.semiDiscretization(speeds(speedIndex), middle, parameters) < 1
            low = middle;
        else
            high = middle;
        end
    end
    limits(speedIndex) = low;
end
out = mill.sim.simulateCuts([speeds, speeds], [0.85 * limits, 1.15 * limits], parameters);
assert(all(out.stable(1:4)), 'a cut below the limit chattered');
assert(~any(out.stable(5:8)), 'a cut above the limit stayed stable');
end
