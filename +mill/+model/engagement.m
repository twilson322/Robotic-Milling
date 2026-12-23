function [entry, leave] = engagement(p)
%ENGAGEMENT Angles (rad) at which a tooth enters and leaves the material, measured clockwise from +y. Down
%   milling starts with the thickest chip and up milling with none.
if p.cut.downMilling
    entry = acos(2 * p.cut.immersion - 1);
    leave = pi;
else
    entry = 0;
    leave = acos(1 - 2 * p.cut.immersion);
end
end
