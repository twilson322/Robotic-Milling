function testStepSizeConverged()
% Doubling the steps per tooth moves a stable cut's vibration by less than 2 percent.
parameters = mill.defaultParameters();
coarse = mill.sim.simulateCuts(12000, 2e-3, parameters, true);
parameters.sim.stepsPerTooth = 2 * parameters.sim.stepsPerTooth;
fine = mill.sim.simulateCuts(12000, 2e-3, parameters, true);
stepsPerTooth = parameters.sim.stepsPerTooth;
coarseEnd = coarse.y(end - 5 * stepsPerTooth / 2 + 1:end);
fineEnd = fine.y(end - 5 * stepsPerTooth + 1:end);
change = abs((max(coarseEnd) - min(coarseEnd)) / (max(fineEnd) - min(fineEnd)) - 1);
assert(change < 0.02, 'vibration changed by %.1f%%', 100 * change);
end
