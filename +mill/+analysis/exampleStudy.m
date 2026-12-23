function study = exampleStudy(parameters)
%EXAMPLESTUDY One chattering cut left alone, answered with a new spindle speed, and held by the
%damper.
dynamics = mill.robot.toolDynamics([], 0, parameters);
base = struct('teeth', parameters.example.teeth, 'stepsPerTooth', ...
    parameters.detector.stepsPerTooth, 'damper', false, 'react', false, 'tapTest', true, ...
    'noise_mps2', parameters.detector.noise_mps2);
react = base;
react.react = true;
damper = base;
damper.damper = true;
study.names = {'alone', 'speed', 'damper'};
study.runs = {};
settings = {base, react, damper};
for cutIndex = 1:3
    randn('state', 3); %#ok<RAND>
    study.runs{cutIndex} = mill.sim.simulateCut(parameters.example.speed_rpm, ...
        parameters.example.depth_m, dynamics, parameters, settings{cutIndex});
end
end
