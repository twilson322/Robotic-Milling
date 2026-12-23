function testStepSizeConverged()
% Doubling the steps per tooth moves a stable cut's vibration by less than 2 percent.
p = mill.defaultParameters();
coarse = mill.sim.simulateCuts(12000, 2e-3, p, true);
p.sim.stepsPerTooth = 2 * p.sim.stepsPerTooth;
fine = mill.sim.simulateCuts(12000, 2e-3, p, true);
S = p.sim.stepsPerTooth;
a = coarse.y(end - 5 * S / 2 + 1:end);
b = fine.y(end - 5 * S + 1:end);
change = abs((max(a) - min(a)) / (max(b) - min(b)) - 1);
assert(change < 0.02, 'vibration changed by %.1f%%', 100 * change);
end
