function shift = pushOff(dynamics, p)
%PUSHOFF How far the mean cutting force moves the tool across the feed, per meter of depth.
steady = -dynamics.C * (dynamics.A \ dynamics.B) * mill.model.meanForce(p);
shift = abs(steady(2));
end
