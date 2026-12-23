function testThermalExpansion()
%TESTTHERMALEXPANSION A uniformly warmed free chuck grows by expansion times temperature times
%   distance from its center, and steady heat leaves through the cooled faces at the temperature the
%   balance gives.
parameters = stage.defaultParameters();
heatModel = stage.heat.chuckModel(parameters);
displacement = heatModel.expand * ones(numel(heatModel.X), 1);
wanted = parameters.heat.expansion_pK * reshape([heatModel.X(:), heatModel.Y(:)]', [], 1);
assert(norm(displacement - wanted) < 1e-6 * norm(wanted), 'uniform expansion is off by %.2g', ...
    norm(displacement - wanted) / norm(wanted));
heat = heatModel.interpolate([0.05, -0.03])' * 10;
steady = heatModel.conduction \ heat;
average = sum(heatModel.capacity * steady) / sum(heatModel.capacity(:));
balance = 10 / (2 * parameters.heat.cooling_Wpm2K * parameters.six.side_m^2);
assert(abs(average / balance - 1) < 1e-6, 'average %.4f K, balance %.4f K', average, balance);
end
