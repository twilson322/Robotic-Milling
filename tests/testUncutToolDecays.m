function testUncutToolDecays()
% With almost no depth, the semi-discretization returns the decay of the slower-damped mode over a tooth
% period, which has a closed form.
p = mill.defaultParameters();
speed = 9000;
period = 60 / (p.tool.teeth * speed);
expected = exp(-min(p.tool.damping .* p.tool.frequency_Hz) * 2 * pi * period);
found = mill.stability.semiDiscretization(speed, 1e-12, p);
assert(abs(found / expected - 1) < 1e-6, 'decay %.6f, expected %.6f', found, expected);
end
