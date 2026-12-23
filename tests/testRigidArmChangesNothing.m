function testRigidArmChangesNothing()
% On an arm a million times stiffer, the tool's stability is that of Part 1, computed by separate
% code.
parameters = mill.defaultParameters();
stiff = parameters;
stiff.robot.jointStiffness_Nmprad = 1e6 * parameters.robot.jointStiffness_Nmprad;
joints = mill.robot.reach([1.75, 0.25, 0.75], 0, parameters);
onArm = mill.stability.growthPerTooth(9200, 2e-3, mill.robot.toolDynamics(joints, 0, stiff), stiff);
alone = mill.stability.semiDiscretization(9200, 2e-3, parameters);
assert(abs(onArm / alone - 1) < 1e-4, 'growth %.6f on the arm, %.6f alone', onArm, alone);
end
