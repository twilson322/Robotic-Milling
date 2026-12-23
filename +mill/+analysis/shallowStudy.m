function r = shallowStudy(p)
%SHALLOWSTUDY The same maps for a cut that barely touches the side of the part, where each tooth hits like a
%   tap and averaging the cut over a turn stops being a fair picture.
p.cut.immersion = p.study.lowImmersion;
r = mill.analysis.mapStudy(p, p.study.lowDepths_m);
end
