function m = modalMatrices(p)
%MODALMATRICES Mass, damping and stiffness of the tool tip's two modes as vectors [x, y].
w = 2 * pi * p.tool.frequency_Hz;
m.stiffness = p.tool.stiffness_Npm;
m.mass = m.stiffness ./ w.^2;
m.damping = 2 * p.tool.damping .* w .* m.mass;
end
