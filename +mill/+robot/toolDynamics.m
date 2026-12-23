function d = toolDynamics(q, feedAngle_rad, p, damper)
%TOOLDYNAMICS Linear dynamics of the tool tip on the arm at joint angles q, in the cut's own frame: input is
%   the cutting force [along the feed; across it] and output the tip's position in the same directions.
%   feedAngle_rad is the feed's direction in the base frame. The arm contributes its six joint modes, and
%   the tool its two from p.tool, which stay aligned with the base axes as the spindle is.
%   q = [] leaves the arm out. With damper true the spindle's active damper is included.
%   d.A, d.B, d.C, and d.nose, the row pair that gives the spindle nose's velocity.
turn = [cos(feedAngle_rad), sin(feedAngle_rad); -sin(feedAngle_rad), cos(feedAngle_rad)];
[w, zeta, tip, nose] = deal([], [], zeros(2, 0), zeros(2, 0));
if ~isempty(q)
    k = mill.robot.kinematics(q, p);
    stiffness = diag(p.robot.jointStiffness_Nmprad);
    [V, D] = eig(stiffness, (k.massMatrix + k.massMatrix') / 2);
    V = V ./ sqrt(sum(V .* (k.massMatrix * V), 1));
    w = sqrt(diag(D))';
    zeta = p.robot.modalDamping * ones(1, 6);
    tip = turn * k.jacobian(1:2, :) * V;
    nose = tip;
end
m = mill.model.modalMatrices(p);
toolShape = turn * diag(1 ./ sqrt(m.mass));
w = [w, 2 * pi * p.tool.frequency_Hz];
zeta = [zeta, p.tool.damping];
tip = [tip, toolShape];
nose = [nose, turn * diag(p.damper.noseShare ./ sqrt(m.mass))];
count = numel(w);
A = [zeros(count), eye(count); -diag(w.^2), -diag(2 * zeta .* w)];
B = [zeros(count, 2); tip'];
C = [tip, zeros(2, count)];
noseSpeed = [zeros(2, count), nose];
if nargin > 3 && damper
    [A, B, C, noseSpeed] = addDamper(A, B, C, noseSpeed, nose, count, p.damper);
end
d = struct('A', A, 'B', B, 'C', C, 'nose', noseSpeed, 'modes', count);
end

function [A, B, C, noseSpeed] = addDamper(A, B, C, noseSpeed, nose, count, c)
% Velocity feedback on each axis of the nose through a high-pass, the actuator's lag and a first-order Pade
% delay. States added per axis: high-pass, actuator, delay.
n = size(A, 1);
high = 2 * pi * c.highPass_Hz;
low = 2 * pi * c.bandwidth_Hz;
late = 2 / c.delay_s;
force = [zeros(count, 2); nose'];
big = zeros(n + 6);
big(1:n, 1:n) = A;
for axis = 1:2
    h = n + axis;
    a = n + 2 + axis;
    d = n + 4 + axis;
    v = noseSpeed(axis, :);
    big(h, 1:n) = high * v;
    big(h, h) = -high;
    % Wanted force -gain * (v - h), lagged by the actuator.
    big(a, 1:n) = -low * c.gain_Nspm * v;
    big(a, h) = low * c.gain_Nspm;
    big(a, a) = -low;
    % Delayed force 2 * d - a, with d following a at the Pade rate.
    big(d, a) = late;
    big(d, d) = -late;
    big(1:n, d) = big(1:n, d) + 2 * force(:, axis);
    big(1:n, a) = big(1:n, a) - force(:, axis);
end
A = big;
B = [B; zeros(6, 2)];
C = [C, zeros(2, 6)];
noseSpeed = [noseSpeed, zeros(2, 6)];
end
