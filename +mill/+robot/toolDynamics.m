function dynamics = toolDynamics(joints, feedAngle_rad, parameters, damper)
%TOOLDYNAMICS Linear dynamics of the tool tip on the arm at joint angles q, in the cut's own frame:
%   input is the cutting force [along the feed; across it] and output the tip's position in the same
%   directions. feedAngle_rad is the feed's direction in the base frame. The arm contributes its six
%   joint modes, and the tool its two from parameters.tool, which stay aligned with the base axes as
%   the spindle is. q = [] leaves the arm out. With damper true the spindle's active damper is
%   included. d.A, d.B, d.C, and dynamics.nose, the row pair that gives the spindle nose's velocity.
turn = [cos(feedAngle_rad), sin(feedAngle_rad); -sin(feedAngle_rad), cos(feedAngle_rad)];
[frequencies_radps, zeta, tip, nose] = deal([], [], zeros(2, 0), zeros(2, 0));
if ~isempty(joints)
    k = mill.robot.kinematics(joints, parameters);
    stiffness = diag(parameters.robot.jointStiffness_Nmprad);
    [V, D] = eig(stiffness, (k.massMatrix + k.massMatrix') / 2);
    V = V ./ sqrt(sum(V .* (k.massMatrix * V), 1));
    frequencies_radps = sqrt(diag(D))';
    zeta = parameters.robot.modalDamping * ones(1, 6);
    tip = turn * k.jacobian(1:2, :) * V;
    nose = tip;
end
modal = mill.model.modalMatrices(parameters);
toolShape = turn * diag(1 ./ sqrt(modal.mass));
frequencies_radps = [frequencies_radps, 2 * pi * parameters.tool.frequency_Hz];
zeta = [zeta, parameters.tool.damping];
tip = [tip, toolShape];
nose = [nose, turn * diag(parameters.damper.noseShare ./ sqrt(modal.mass))];
count = numel(frequencies_radps);
A = [zeros(count), eye(count); -diag(frequencies_radps.^2), -diag(2 * zeta .* frequencies_radps)];
B = [zeros(count, 2); tip'];
C = [tip, zeros(2, count)];
noseSpeed = [zeros(2, count), nose];
if nargin > 3 && damper
    [A, B, C, noseSpeed] = addDamper(A, B, C, noseSpeed, nose, count, parameters.damper);
end
dynamics = struct('A', A, 'B', B, 'C', C, 'nose', noseSpeed, 'modes', count);
end

function [A, B, C, noseSpeed] = addDamper(A, B, C, noseSpeed, nose, count, damper)
% Velocity feedback on each axis of the nose through a high-pass, the actuator's lag and a
% first-order Pade delay. States added per axis: high-pass, actuator, delay.
n = size(A, 1);
high = 2 * pi * damper.highPass_Hz;
low = 2 * pi * damper.bandwidth_Hz;
late = 2 / damper.delay_s;
force = [zeros(count, 2); nose'];
big = zeros(n + 6);
big(1:n, 1:n) = A;
for axis = 1:2
    toolVelocity = n + axis;
    damperVelocity = n + 2 + axis;
    damperPosition = n + 4 + axis;
    speedRow = noseSpeed(axis, :);
    big(toolVelocity, 1:n) = high * speedRow;
    big(toolVelocity, toolVelocity) = -high;
    % Wanted force -gain * (v - h), lagged by the actuator.
    big(damperVelocity, 1:n) = -low * damper.gain_Nspm * speedRow;
    big(damperVelocity, toolVelocity) = low * damper.gain_Nspm;
    big(damperVelocity, damperVelocity) = -low;
    % Delayed force 2 * d - a, with d following a at the Pade rate.
    big(damperPosition, damperVelocity) = late;
    big(damperPosition, damperPosition) = -late;
    big(1:n, damperPosition) = big(1:n, damperPosition) + 2 * force(:, axis);
    big(1:n, damperVelocity) = big(1:n, damperVelocity) - force(:, axis);
end
A = big;
B = [B; zeros(6, 2)];
C = [C, zeros(2, 6)];
noseSpeed = [noseSpeed, zeros(2, 6)];
end
