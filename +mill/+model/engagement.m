function [entry, leave] = engagement(parameters)
%ENGAGEMENT Angles (rad) at which a tooth enters and leaves the material, measured clockwise from
%   +y. Down milling starts with the thickest chip and up milling with none.
if parameters.cut.downMilling
    entry = acos(2 * parameters.cut.immersion - 1);
    leave = pi;
else
    entry = 0;
    leave = acos(1 - 2 * parameters.cut.immersion);
end
end
