function modal = modalMatrices(parameters)
%MODALMATRICES Mass, damping and stiffness of the tool tip's two modes as vectors [x, y].
omega = 2 * pi * parameters.tool.frequency_Hz;
modal.stiffness = parameters.tool.stiffness_Npm;
modal.mass = modal.stiffness ./ omega.^2;
modal.damping = 2 * parameters.tool.damping .* omega .* modal.mass;
end
