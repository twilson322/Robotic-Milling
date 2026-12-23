function A = averageDirectionMatrix(parameters)
%AVERAGEDIRECTIONMATRIX The direction matrix averaged over one turn, from its closed-form integrals.
[entry, leave] = mill.model.engagement(parameters);
radialShare = parameters.cut.radialShare;
sineSquared = @(angle) angle / 2 - sin(2 * angle) / 4;
cosineSquared = @(angle) angle / 2 + sin(2 * angle) / 4;
sineCosine = @(angle) sin(angle)^2 / 2;
S = sineSquared(leave) - sineSquared(entry);
C = cosineSquared(leave) - cosineSquared(entry);
X = sineCosine(leave) - sineCosine(entry);
A = parameters.tool.teeth / (2 * pi) * [-X - radialShare * S, -C - radialShare * X;
    S - radialShare * X, X - radialShare * C];
end
