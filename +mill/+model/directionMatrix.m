function A = directionMatrix(angle, parameters)
%DIRECTIONMATRIX Cutting force on the tool per depth, per tangential coefficient and per meter of
%   change in the tip's position since the last tooth, for the first tooth at the given angle (rad).
%   Each tooth in the cut removes a chip as thick as the change along its own radius.
[entry, leave] = mill.model.engagement(parameters);
A = zeros(2);
for tooth = 0:parameters.tool.teeth - 1
    phi = mod(angle + 2 * pi * tooth / parameters.tool.teeth, 2 * pi);
    if phi >= entry && phi < leave
        A = A + forceDirection(phi, parameters) * [sin(phi), cos(phi)];
    end
end
end

function direction = forceDirection(phi, parameters)
radialShare = parameters.cut.radialShare;
direction = [-cos(phi) - radialShare * sin(phi); sin(phi) - radialShare * cos(phi)];
end
