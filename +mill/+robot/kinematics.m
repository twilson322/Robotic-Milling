function k = kinematics(q, p)
%KINEMATICS Tool pose, tool Jacobian and joint-space mass matrix of the arm at joint angles q (rad).
%   The base's z axis points up. At q = 0 the upper arm points up, the forearm points along +x and the
%   spindle hangs straight down from its end. Joints: 1 about z, 2 and 3 pitch the upper arm and forearm
%   forward and down, 4 rolls the forearm, 5 pitches the wrist, and 6 turns the flange about its axis.
r = p.robot;
R = eye(3);
origin = [0; 0; 0];
[axes_, joints] = deal(zeros(3, 6));
bodies = zeros(3, 4);
masses = [r.upperArmMass_kg, r.forearmMass_kg, r.wristMass_kg, r.spindleMass_kg];
carriedBy = [2, 3, 5, 6];
turns = {[0; 0; 1], [0; 1; 0], [0; 1; 0], [1; 0; 0], [0; 1; 0], [1; 0; 0]};
offsets = {[r.shoulderOffset_m; 0; r.shoulderHeight_m], [0; 0; r.upperArm_m], [r.forearm_m; 0; 0], [0; 0; 0], [0; 0; 0], [r.tipAhead_m; 0; -r.tipBelow_m]};
centers = {[], [0; 0; r.upperArm_m / 2], [0.4 * r.forearm_m; 0; 0], [], [0.1; 0; 0], [0.25; 0; -0.15]};
for joint = 1:6
    axes_(:, joint) = R * turns{joint};
    joints(:, joint) = origin;
    R = R * rotation(turns{joint}, q(joint));
    body = find(carriedBy == joint);
    if ~isempty(body)
        bodies(:, body) = origin + R * centers{joint};
    end
    origin = origin + R * offsets{joint};
end
k.tip = origin;
k.rotation = R;
k.jacobian = [cross(axes_, origin - joints); axes_];
M = diag(r.jointInertia_kgm2);
for body = 1:4
    moved = 1:carriedBy(body);
    J = zeros(3, 6);
    J(:, moved) = cross(axes_(:, moved), bodies(:, body) - joints(:, moved));
    M = M + masses(body) * (J' * J);
end
k.massMatrix = M;
end

function R = rotation(axis, angle)
K = [0, -axis(3), axis(2); axis(3), 0, -axis(1); -axis(2), axis(1), 0];
R = eye(3) + sin(angle) * K + (1 - cos(angle)) * K^2;
end
