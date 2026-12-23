function arm = kinematics(angles, parameters)
%KINEMATICS Tool pose, tool Jacobian and joint-space mass matrix of the arm at joint angles q (rad).
%   The base's z axis points up. At q = 0 the upper arm points up, the forearm points along +x and
%   the spindle hangs straight down from its end. Joints: 1 about z, 2 and 3 pitch the upper arm and
%   forearm forward and down, 4 rolls the forearm, 5 pitches the wrist, and 6 turns the flange about
%   its axis.
robot = parameters.robot;
R = eye(3);
origin = [0; 0; 0];
[axes_, joints] = deal(zeros(3, 6));
bodies = zeros(3, 4);
masses = [robot.upperArmMass_kg, robot.forearmMass_kg, robot.wristMass_kg, robot.spindleMass_kg];
carriedBy = [2, 3, 5, 6];
turns = {[0; 0; 1], [0; 1; 0], [0; 1; 0], [1; 0; 0], [0; 1; 0], [1; 0; 0]};
offsets = {[robot.shoulderOffset_m;
    0;
    robot.shoulderHeight_m], [0;
    0;
    robot.upperArm_m], [robot.forearm_m;
    0;
    0], [0;
    0;
    0], [0;
    0;
    0], [robot.tipAhead_m;
    0;
    -robot.tipBelow_m]};
centers = {[], [0;
    0;
    robot.upperArm_m / 2], [0.4 * robot.forearm_m;
    0;
    0], [], [0.1;
    0;
    0], [0.25;
    0;
    -0.15]};
for joint = 1:6
    axes_(:, joint) = R * turns{joint};
    joints(:, joint) = origin;
    R = R * rotation(turns{joint}, angles(joint));
    body = find(carriedBy == joint);
    if ~isempty(body)
        bodies(:, body) = origin + R * centers{joint};
    end
    origin = origin + R * offsets{joint};
end
arm.tip = origin;
arm.rotation = R;
arm.jacobian = [cross(axes_, origin - joints); axes_];
M = diag(robot.jointInertia_kgm2);
for body = 1:4
    moved = 1:carriedBy(body);
    J = zeros(3, 6);
    J(:, moved) = cross(axes_(:, moved), bodies(:, body) - joints(:, moved));
    M = M + masses(body) * (J' * J);
end
arm.massMatrix = M;
end

function R = rotation(axis, angle)
K = [0, -axis(3), axis(2); axis(3), 0, -axis(1); -axis(2), axis(1), 0];
R = eye(3) + sin(angle) * K + (1 - cos(angle)) * K^2;
end
