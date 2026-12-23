function testDetectorHearsChatter()
% The detector calls a cut far above the limit, stays silent in one far below it, and the new speed
% settles the first.
parameters = mill.defaultParameters();
dynamics = mill.robot.toolDynamics([], 0, parameters);
options = struct('teeth', 160, 'stepsPerTooth', 120, 'damper', false, 'react', true, 'tapTest', ...
    true, 'noise_mps2', parameters.detector.noise_mps2);
randn('state', 1); %#ok<RAND>
loud = mill.sim.simulateCut(9200, 3e-3, dynamics, parameters, options);
quiet = mill.sim.simulateCut(11800, 3e-3, dynamics, parameters, options);
assert(loud.alarmTooth > 0 && loud.stable, 'alarm at tooth %d, stable %d', loud.alarmTooth, ...
    loud.stable);
assert(quiet.alarmTooth == 0, 'false alarm at tooth %d', quiet.alarmTooth);
end
