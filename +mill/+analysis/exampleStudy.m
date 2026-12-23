function study = exampleStudy(p)
%EXAMPLESTUDY One chattering cut left alone, answered with a new spindle speed, and held by the damper.
dynamics = mill.robot.toolDynamics([], 0, p);
base = struct('teeth', p.example.teeth, 'stepsPerTooth', p.detector.stepsPerTooth, 'damper', false, 'react', false, 'tapTest', true, 'noise_mps2', p.detector.noise_mps2);
react = base;
react.react = true;
damper = base;
damper.damper = true;
study.names = {'alone', 'speed', 'damper'};
study.runs = {};
settings = {base, react, damper};
for k = 1:3
    randn('state', 3); %#ok<RAND>
    study.runs{k} = mill.sim.simulateCut(p.example.speed_rpm, p.example.depth_m, dynamics, p, settings{k});
end
end
