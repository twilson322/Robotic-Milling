function limit_m = frequencyBoundary(speeds_rpm, parameters)
%FREQUENCYBOUNDARY Largest stable depth (m) at each speed from the zero-order frequency solution:
%   the cut is replaced by its average over a turn, and the depth and speed at which the loop just
%   oscillates are solved for every possible chatter frequency.
modal = mill.model.modalMatrices(parameters);
A = mill.model.averageDirectionMatrix(parameters) * parameters.cut.tangential_Npm2;
frequencies = linspace(0.4 * min(parameters.tool.frequency_Hz), ...
    3 * max(parameters.tool.frequency_Hz), 12000);
depth = nan(2, numel(frequencies));
phase = nan(2, numel(frequencies));
previous = [];
for frequencyIndex = 1:numel(frequencies)
    omega = 2 * pi * frequencies(frequencyIndex);
    G = diag(1 ./ (modal.stiffness - modal.mass * omega^2 + 1i * modal.damping * omega));
    eigenvalues = eig(G * A);
    % Keep each eigenvalue on its own branch from one frequency to the next.
    if ~isempty(previous) && abs(eigenvalues(1) - previous(1)) + ...
        abs(eigenvalues(2) - previous(2)) > abs(eigenvalues(1) - previous(2)) + ...
        abs(eigenvalues(2) - previous(1))
        eigenvalues = eigenvalues([2, 1]);
    end
    previous = eigenvalues;
    inverseEigenvalues = 1 ./ eigenvalues;
    possible = real(inverseEigenvalues) > 0;
    depths = abs(inverseEigenvalues).^2 ./ (2 * real(inverseEigenvalues));
    depth(possible, frequencyIndex) = depths(possible);
    turn = pi - 2 * angle(inverseEigenvalues);
    phase(possible, frequencyIndex) = turn(possible);
end
limit_m = inf(size(speeds_rpm));
lobes = 0:ceil(60 * max(frequencies) / (parameters.tool.teeth * min(speeds_rpm)));
for branch = 1:2
    for lobe = lobes
        period = (phase(branch, :) + 2 * pi * lobe) ./ (2 * pi * frequencies);
        n = 60 ./ (parameters.tool.teeth * period);
        limit_m = min(limit_m, lowerEnvelope(n, depth(branch, :), speeds_rpm));
    end
end
end

function value = lowerEnvelope(branchSpeeds, branchDepths, speeds)
% The curve can double back in speed, so each of its segments is tested on its own.
value = inf(size(speeds));
usable = find(isfinite(branchSpeeds(1:end - 1)) & isfinite(branchSpeeds(2:end)));
for k = usable
    low = min(branchSpeeds(k), branchSpeeds(k + 1));
    high = max(branchSpeeds(k), branchSpeeds(k + 1));
    inside = find(speeds >= low & speeds <= high);
    if ~isempty(inside) && high > low
        share = (speeds(inside) - branchSpeeds(k)) / (branchSpeeds(k + 1) - branchSpeeds(k));
        value(inside) = min(value(inside), branchDepths(k) + ...
            share * (branchDepths(k + 1) - branchDepths(k)));
    end
end
end
