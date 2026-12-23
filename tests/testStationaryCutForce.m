function testStationaryCutForce()
% With a tool a million times stiffer, the simulated peak force is the depth times the feed times the cutting
% coefficients, with no vibration in it.
p = mill.defaultParameters();
p.tool.stiffness_Npm = 1e6 * p.tool.stiffness_Npm;
depth = 1e-3;
out = mill.sim.simulateCuts(9000, depth, p, true);
expected = depth * p.cut.tangential_Npm2 * p.cut.feedPerTooth_m * hypot(1, p.cut.radialShare);
found = max(out.force(end - 5 * p.sim.stepsPerTooth:end));
assert(abs(found / expected - 1) < 1e-3, 'peak force %.3f N, expected %.3f N', found, expected);
end
