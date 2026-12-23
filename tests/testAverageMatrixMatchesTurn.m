function testAverageMatrixMatchesTurn()
% The closed-form average of the direction matrix matches a numerical average over one turn, for
% both milling directions.
parameters = mill.defaultParameters();
for down = [true, false]
    parameters.cut.downMilling = down;
    total = zeros(2);
    count = 20000;
    for k = 0:count - 1
        total = total + mill.model.directionMatrix(2 * pi * (k + 0.5) / count, parameters) / count;
    end
    difference = max(max(abs(total - mill.model.averageDirectionMatrix(parameters))));
    assert(difference < 1e-4, 'average differs by %.2e', difference);
end
end
