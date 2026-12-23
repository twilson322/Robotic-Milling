function limit_m = frequencyBoundary(speeds_rpm, p)
%FREQUENCYBOUNDARY Largest stable depth (m) at each speed from the zero-order frequency solution: the cut
%   is replaced by its average over a turn, and the depth and speed at which the loop just oscillates are
%   solved for every possible chatter frequency.
m = mill.model.modalMatrices(p);
A = mill.model.averageDirectionMatrix(p) * p.cut.tangential_Npm2;
frequencies = linspace(0.4 * min(p.tool.frequency_Hz), 3 * max(p.tool.frequency_Hz), 12000);
depth = nan(2, numel(frequencies));
phase = nan(2, numel(frequencies));
previous = [];
for k = 1:numel(frequencies)
    w = 2 * pi * frequencies(k);
    G = diag(1 ./ (m.stiffness - m.mass * w^2 + 1i * m.damping * w));
    mu = eig(G * A);
    % Keep each eigenvalue on its own branch from one frequency to the next.
    if ~isempty(previous) && abs(mu(1) - previous(1)) + abs(mu(2) - previous(2)) > abs(mu(1) - previous(2)) + abs(mu(2) - previous(1))
        mu = mu([2, 1]);
    end
    previous = mu;
    z = 1 ./ mu;
    possible = real(z) > 0;
    d = abs(z).^2 ./ (2 * real(z));
    depth(possible, k) = d(possible);
    turn = pi - 2 * angle(z);
    phase(possible, k) = turn(possible);
end
limit_m = inf(size(speeds_rpm));
lobes = 0:ceil(60 * max(frequencies) / (p.tool.teeth * min(speeds_rpm)));
for branch = 1:2
    for lobe = lobes
        period = (phase(branch, :) + 2 * pi * lobe) ./ (2 * pi * frequencies);
        n = 60 ./ (p.tool.teeth * period);
        limit_m = min(limit_m, lowerEnvelope(n, depth(branch, :), speeds_rpm));
    end
end
end

function value = lowerEnvelope(x, y, at)
% The curve can double back in speed, so each of its segments is tested on its own.
value = inf(size(at));
usable = find(isfinite(x(1:end - 1)) & isfinite(x(2:end)));
for k = usable
    low = min(x(k), x(k + 1));
    high = max(x(k), x(k + 1));
    inside = find(at >= low & at <= high);
    if ~isempty(inside) && high > low
        share = (at(inside) - x(k)) / (x(k + 1) - x(k));
        value(inside) = min(value(inside), y(k) + share * (y(k + 1) - y(k)));
    end
end
end
