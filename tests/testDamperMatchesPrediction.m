function testDamperMatchesPrediction()
% The damper written into the linear model and the damper stepped inside the simulation agree on
% either side of the limit, with the force limit lifted.
parameters = mill.defaultParameters();
parameters.damper.maxForce_N = 1e6;
speed = 9200;
limit = mill.stability.deepestStable(speed, mill.robot.toolDynamics([], 0, parameters, true), ...
    parameters, 25e-3);
plain = mill.robot.toolDynamics([], 0, parameters);
options = struct('teeth', 160, 'stepsPerTooth', 200, 'damper', true, 'react', false, 'tapTest', ...
    false, 'noise_mps2', 0);
below = mill.sim.simulateCut(speed, 0.85 * limit, plain, parameters, options);
above = mill.sim.simulateCut(speed, 1.2 * limit, plain, parameters, options);
assert(below.stable && ~above.stable, 'verdicts %d and %d around %.2f mm', below.stable, ...
    above.stable, 1e3 * limit);
end
