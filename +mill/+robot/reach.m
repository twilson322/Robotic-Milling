function [joints, reached] = reach(tip_m, turn_rad, parameters, start)
%REACH Joint angles that put the tool tip at tip_m with the spindle pointing straight down and the
%   arm turned by turn_rad about the spindle's axis, by Newton's method from start. The turn is the
%   direction in which the flange points, measured from the base's x axis.
if nargin < 4 || isempty(start)
    start = [atan2(tip_m(2), tip_m(1)); 0.2; 0.3; 0.1; -0.5; -0.1];
end
joints = start;
reached = false;
for pass = 1:60
    k = mill.robot.kinematics(joints, parameters);
    wanted = pose(turn_rad);
    difference = wanted * k.rotation';
    angle_ = 0.5 * [difference(3, 2) - difference(2, 3);
        difference(1, 3) - difference(3, 1);
        difference(2, 1) - difference(1, 2)];
    error_ = [tip_m(:) - k.tip; angle_];
    if norm(error_) < 1e-10
        reached = true;
        joints = mod(joints + pi, 2 * pi) - pi;
        return
    end
    jacobian = k.jacobian;
    change = jacobian' * ((jacobian * jacobian' + 1e-8 * eye(6)) \ error_);
    joints = joints + change * min(1, 0.4 / max(abs(change)));
end
end

function R = pose(turn)
% The flange's x axis is level and points along the turn, and its z axis points up.
R = [cos(turn), -sin(turn), 0; sin(turn), cos(turn), 0; 0, 0, 1];
end
