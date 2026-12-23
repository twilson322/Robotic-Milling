function testStationaryCutForce()
% With a tool a million times stiffer, the simulated peak force is the depth times the feed times
% the cutting coefficients, with no vibration in it.
parameters = mill.defaultParameters();
parameters.tool.stiffness_Npm = 1e6 * parameters.tool.stiffness_Npm;
depth = 1e-3;
out = mill.sim.simulateCuts(9000, depth, parameters, true);
expected = depth * parameters.cut.tangential_Npm2 * parameters.cut.feedPerTooth_m * ...
    hypot(1, parameters.cut.radialShare);
found = max(out.force(end - 5 * parameters.sim.stepsPerTooth:end));
assert(abs(found / expected - 1) < 1e-3, 'peak force %.3f N, expected %.3f N', found, expected);
end
