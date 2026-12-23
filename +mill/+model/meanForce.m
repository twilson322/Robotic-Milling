function force_N = meanForce(parameters)
%MEANFORCE Average cutting force [along the feed; across it] over a turn, in newtons per meter of
%   depth, for a tool that does not vibrate.
[entry, leave] = mill.model.engagement(parameters);
phi = linspace(entry, leave, 2001);
radialShare = parameters.cut.radialShare;
chip = parameters.cut.feedPerTooth_m * sin(phi);
share = parameters.tool.teeth / (2 * pi) * (phi(2) - phi(1)) * parameters.cut.tangential_Npm2;
force_N = share * [sum(chip .* (-cos(phi) - radialShare * sin(phi)));
    sum(chip .* (sin(phi) - radialShare * cos(phi)))];
end
