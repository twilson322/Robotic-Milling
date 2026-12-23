function testAverageMatrixMatchesTurn()
% The closed-form average of the direction matrix matches a numerical average over one turn, for both milling
% directions.
p = mill.defaultParameters();
for down = [true, false]
    p.cut.downMilling = down;
    total = zeros(2);
    count = 20000;
    for k = 0:count - 1
        total = total + mill.model.directionMatrix(2 * pi * (k + 0.5) / count, p) / count;
    end
    difference = max(max(abs(total - mill.model.averageDirectionMatrix(p))));
    assert(difference < 1e-4, 'average differs by %.2e', difference);
end
end
