function testArmReachesThePoint()
% The inverse kinematics put the tip where it was sent with the spindle upright, and the Jacobian
% matches finite differences of the tip's position.
parameters = mill.defaultParameters();
target = [1.6, 0.4, 0.8];
turn = 0.5;
[joints, reached] = mill.robot.reach(target, turn, parameters);
arm = mill.robot.kinematics(joints, parameters);
assert(reached && norm(arm.tip' - target) < 1e-9, 'tip missed by %.2g m', norm(arm.tip' - target));
assert(abs(arm.rotation(3, 3) - 1) < 1e-9, 'the spindle is not upright');
step = 1e-6;
for joint = 1:6
    moved = joints;
    moved(joint) = moved(joint) + step;
    after = mill.robot.kinematics(moved, parameters);
    assert(norm((after.tip - arm.tip) / step - arm.jacobian(1:3, joint)) < 1e-5, ...
        'Jacobian column %d is wrong', joint);
end
end
