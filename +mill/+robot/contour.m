function [points, feeds] = contour(parameters)
%CONTOUR Points spread evenly along the rectangle milled in the part, corners avoided, and the
%   feed's direction at each.
pathParameters = parameters.path;
[L, W] = deal(pathParameters.length_m, pathParameters.width_m);
total = 2 * (L + W);
along = ((1:pathParameters.points) - 0.5) / pathParameters.points * total;
points = zeros(pathParameters.points, 3);
feeds = zeros(pathParameters.points, 1);
corners = [-L / 2, -W / 2; L / 2, -W / 2; L / 2, W / 2; -L / 2, W / 2];
sides = [L, W, L, W];
starts = [0, cumsum(sides(1:3))];
for n = 1:pathParameters.points
    side = find(along(n) >= starts, 1, 'last');
    feeds(n) = (side - 1) * pi / 2;
    points(n, :) = pathParameters.center_m + ...
        [corners(side, :) + (along(n) - starts(side)) * [cos(feeds(n)), sin(feeds(n))], 0];
end
end
