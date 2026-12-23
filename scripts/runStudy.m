function runStudy(name)
%RUNSTUDY Run one study ('map', 'shallow', 'cuts', 'posture', 'damping', 'detector', 'example',
%   'placement' or 'uncertainty') with the default parameters and save its result to
%   results/<name>.mat. 'placement' and 'uncertainty' read the plan from results/posture.mat.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
parameters = mill.defaultParameters();
mill.validateParameters(parameters);
switch name
    case 'map'
        result = mill.analysis.mapStudy(parameters);
    case 'shallow'
        result = mill.analysis.shallowStudy(parameters);
    case 'cuts'
        result = mill.analysis.cutStudy(parameters);
    case 'posture'
        result = mill.analysis.postureStudy(parameters);
    case 'damping'
        result = mill.analysis.dampingStudy(parameters);
    case 'detector'
        result = mill.analysis.detectorStudy(parameters);
    case 'example'
        result = mill.analysis.exampleStudy(parameters);
    case 'placement'
        posture = load(fullfile(root, 'results', 'posture.mat'));
        result = mill.analysis.placementStudy(parameters, posture.result);
    case 'uncertainty'
        posture = load(fullfile(root, 'results', 'posture.mat'));
        result = mill.analysis.uncertaintyStudy(parameters, posture.result);
    otherwise
        error('mill:unknownStudy', 'unknown study "%s"', name);
end
results = fullfile(root, 'results');
if ~exist(results, 'dir')
    mkdir(results);
end
saved = struct('result', {result}, 'p', parameters);
save('-v7', fullfile(results, [name, '.mat']), '-struct', 'saved');
fprintf('saved results/%s.mat\n', name);
end
