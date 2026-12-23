function result = shallowStudy(parameters)
%SHALLOWSTUDY The same maps for a cut that barely touches the side of the part, where each tooth
%   hits like a tap and averaging the cut over a turn stops being a fair picture.
parameters.cut.immersion = parameters.study.lowImmersion;
result = mill.analysis.mapStudy(parameters, parameters.study.lowDepths_m);
end
