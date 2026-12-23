function A = averageDirectionMatrix(p)
%AVERAGEDIRECTIONMATRIX The direction matrix averaged over one turn, from its closed-form integrals.
[entry, leave] = mill.model.engagement(p);
kr = p.cut.radialShare;
s2 = @(a) a / 2 - sin(2 * a) / 4;
c2 = @(a) a / 2 + sin(2 * a) / 4;
sc = @(a) sin(a)^2 / 2;
S = s2(leave) - s2(entry);
C = c2(leave) - c2(entry);
X = sc(leave) - sc(entry);
A = p.tool.teeth / (2 * pi) * [-X - kr * S, -C - kr * X; S - kr * X, X - kr * C];
end
