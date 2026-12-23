function testRigidArmChangesNothing()
% On an arm a million times stiffer, the tool's stability is that of Part 1, computed by separate code.
p = mill.defaultParameters();
stiff = p;
stiff.robot.jointStiffness_Nmprad = 1e6 * p.robot.jointStiffness_Nmprad;
q = mill.robot.reach([1.75, 0.25, 0.75], 0, p);
onArm = mill.stability.growthPerTooth(9200, 2e-3, mill.robot.toolDynamics(q, 0, stiff), stiff);
alone = mill.stability.semiDiscretization(9200, 2e-3, p);
assert(abs(onArm / alone - 1) < 1e-4, 'growth %.6f on the arm, %.6f alone', onArm, alone);
end
