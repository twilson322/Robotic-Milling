function testArmCutsMatchPrediction()
% On the arm, a cut 15% below the predicted limit settles in the simulation and one 25% above it
% chatters.
parameters = mill.defaultParameters();
joints = mill.robot.reach([1.75, 0.25, 0.75], 0, parameters);
dynamics = mill.robot.toolDynamics(joints, 0, parameters);
speed = 11900;
limit = mill.stability.deepestStable(speed, dynamics, parameters, parameters.path.depthCeiling_m);
options = struct('leaning', true, 'teeth', parameters.path.checkTeeth, 'stepsPerTooth', 80, ...
    'damper', false, 'react', false, 'tapTest', false, 'noise_mps2', 0);
below = mill.sim.simulateCut(speed, 0.85 * limit, dynamics, parameters, options);
above = mill.sim.simulateCut(speed, 1.25 * limit, dynamics, parameters, options);
assert(below.stable && ~above.stable, 'verdicts %d and %d', below.stable, above.stable);
end
