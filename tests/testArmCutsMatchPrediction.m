function testArmCutsMatchPrediction()
% On the arm, a cut 15% below the predicted limit settles in the simulation and one 25% above it chatters.
p = mill.defaultParameters();
q = mill.robot.reach([1.75, 0.25, 0.75], 0, p);
dynamics = mill.robot.toolDynamics(q, 0, p);
speed = 11900;
limit = mill.stability.deepestStable(speed, dynamics, p, p.path.depthCeiling_m);
options = struct('leaning', true, 'teeth', p.path.checkTeeth, 'stepsPerTooth', 80, 'damper', false, 'react', false, 'tapTest', false, 'noise_mps2', 0);
below = mill.sim.simulateCut(speed, 0.85 * limit, dynamics, p, options);
above = mill.sim.simulateCut(speed, 1.25 * limit, dynamics, p, options);
assert(below.stable && ~above.stable, 'verdicts %d and %d', below.stable, above.stable);
end
