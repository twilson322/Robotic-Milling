function [points, feeds] = contour(p)
%CONTOUR Points spread evenly along the rectangle milled in the part, corners avoided, and the feed's
%   direction at each.
c = p.path;
[L, W] = deal(c.length_m, c.width_m);
total = 2 * (L + W);
along = ((1:c.points) - 0.5) / c.points * total;
points = zeros(c.points, 3);
feeds = zeros(c.points, 1);
corners = [-L / 2, -W / 2; L / 2, -W / 2; L / 2, W / 2; -L / 2, W / 2];
sides = [L, W, L, W];
starts = [0, cumsum(sides(1:3))];
for n = 1:c.points
    side = find(along(n) >= starts, 1, 'last');
    feeds(n) = (side - 1) * pi / 2;
    points(n, :) = c.center_m + [corners(side, :) + (along(n) - starts(side)) * [cos(feeds(n)), sin(feeds(n))], 0];
end
end
