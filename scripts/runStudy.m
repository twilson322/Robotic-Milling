function runStudy(name)
%RUNSTUDY Run one study ('map', 'shallow', 'cuts', 'posture', 'damping', 'detector',
%   'example',
%   'placement' or 'uncertainty')
%   with the default parameters and save its result to results/<name>.mat. 'placement' and 'uncertainty' read the plan from
%   results/posture.mat.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
p = mill.defaultParameters();
mill.validateParameters(p);
switch name
    case 'map'
        result = mill.analysis.mapStudy(p);
    case 'shallow'
        result = mill.analysis.shallowStudy(p);
    case 'cuts'
        result = mill.analysis.cutStudy(p);
    case 'posture'
        result = mill.analysis.postureStudy(p);
    case 'damping'
        result = mill.analysis.dampingStudy(p);
    case 'detector'
        result = mill.analysis.detectorStudy(p);
    case 'example'
        result = mill.analysis.exampleStudy(p);
    case 'placement'
        posture = load(fullfile(root, 'results', 'posture.mat'));
        result = mill.analysis.placementStudy(p, posture.result);
    case 'uncertainty'
        posture = load(fullfile(root, 'results', 'posture.mat'));
        result = mill.analysis.uncertaintyStudy(p, posture.result);
    otherwise
        error('mill:unknownStudy', 'unknown study "%s"', name);
end
results = fullfile(root, 'results');
if ~exist(results, 'dir')
    mkdir(results);
end
save('-v7', fullfile(results, [name, '.mat']), 'result', 'p');
fprintf('saved results/%s.mat\n', name);
end
