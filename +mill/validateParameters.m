function validateParameters(parameters)
%VALIDATEPARAMETERS Rejects values that would make the model meaningless, naming the parameter.
check(parameters.tool.teeth >= 1 && parameters.tool.teeth == round(parameters.tool.teeth), ...
    'tool.teeth must be a positive whole number');
check(all(parameters.tool.frequency_Hz > 0) && all(parameters.tool.stiffness_Npm > 0) && ...
    all(parameters.tool.damping > 0), ...
    'tool frequencies, stiffnesses and damping ratios must be positive');
check(parameters.cut.immersion > 0 && parameters.cut.immersion <= 1, ...
    'cut.immersion must lie between 0 and 1');
check(parameters.cut.tangential_Npm2 > 1e6, ...
    'cut.tangential_Npm2 is in N/m^2, so 800 N/mm^2 is 800e6');
check(all(parameters.map.speeds_rpm > 0) && all(parameters.map.depths_m > 0), ...
    'map.speeds_rpm and map.depths_m must be positive');
end

function check(condition, message)
if ~condition
    error('mill:invalidParameter', '%s', message);
end
end
