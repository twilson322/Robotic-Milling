function testArmReachesThePoint()
% The inverse kinematics put the tip where it was sent with the spindle upright, and the Jacobian matches
% finite differences of the tip's position.
p = mill.defaultParameters();
target = [1.6, 0.4, 0.8];
turn = 0.5;
[q, ok] = mill.robot.reach(target, turn, p);
k = mill.robot.kinematics(q, p);
assert(ok && norm(k.tip' - target) < 1e-9, 'tip missed by %.2g m', norm(k.tip' - target));
assert(abs(k.rotation(3, 3) - 1) < 1e-9, 'the spindle is not upright');
step = 1e-6;
for joint = 1:6
    moved = q;
    moved(joint) = moved(joint) + step;
    after = mill.robot.kinematics(moved, p);
    assert(norm((after.tip - k.tip) / step - k.jacobian(1:3, joint)) < 1e-5, 'Jacobian column %d is wrong', joint);
end
end
