function force_N = meanForce(p)
%MEANFORCE Average cutting force [along the feed; across it] over a turn, in newtons per meter of depth, for
%   a tool that does not vibrate.
[entry, leave] = mill.model.engagement(p);
phi = linspace(entry, leave, 2001);
kr = p.cut.radialShare;
chip = p.cut.feedPerTooth_m * sin(phi);
share = p.tool.teeth / (2 * pi) * (phi(2) - phi(1)) * p.cut.tangential_Npm2;
force_N = share * [sum(chip .* (-cos(phi) - kr * sin(phi))); sum(chip .* (sin(phi) - kr * cos(phi)))];
end
