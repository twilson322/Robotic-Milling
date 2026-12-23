function testTurningBoundary()
% With the cutting direction held constant the problem is turning, whose stability limit is known exactly. The
% frequency solution must reproduce the textbook minimum depth 2*k*zeta*(1-zeta)/coefficient for one mode pushed
% along its own motion, as the average down-milling cut pushes this one.
p = mill.defaultParameters();
p.tool.stiffness_Npm = [p.tool.stiffness_Npm(1), 1e15];
A = mill.model.averageDirectionMatrix(p) * p.cut.tangential_Npm2;
zeta = p.tool.damping(1);
assert(A(1, 1) > 0, 'the average cut no longer pushes the tool along its motion');
expected = 2 * p.tool.stiffness_Npm(1) * zeta * (1 - zeta) / A(1, 1);
found = min(mill.stability.frequencyBoundary(linspace(5000, 6500, 1501), p));
assert(abs(found / expected - 1) < 0.005, 'minimum depth %.4f mm, expected %.4f mm', 1e3 * found, 1e3 * expected);
end
