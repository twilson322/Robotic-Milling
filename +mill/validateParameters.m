function validateParameters(p)
%VALIDATEPARAMETERS Rejects values that would make the model meaningless, naming the parameter.
check(p.tool.teeth >= 1 && p.tool.teeth == round(p.tool.teeth), 'tool.teeth must be a positive whole number');
check(all(p.tool.frequency_Hz > 0) && all(p.tool.stiffness_Npm > 0) && all(p.tool.damping > 0), 'tool frequencies, stiffnesses and damping ratios must be positive');
check(p.cut.immersion > 0 && p.cut.immersion <= 1, 'cut.immersion must lie between 0 and 1');
check(p.cut.tangential_Npm2 > 1e6, 'cut.tangential_Npm2 is in N/m^2, so 800 N/mm^2 is 800e6');
check(all(p.map.speeds_rpm > 0) && all(p.map.depths_m > 0), 'map.speeds_rpm and map.depths_m must be positive');
end

function check(condition, message)
if ~condition
    error('mill:invalidParameter', '%s', message);
end
end
