function testThermalExpansion()
%TESTTHERMALEXPANSION A uniformly warmed free chuck grows by expansion times temperature times distance from
%   its center, and steady heat leaves through the cooled faces at the temperature the balance gives.
p = stage.defaultParameters();
m = stage.heat.chuckModel(p);
u = m.expand * ones(numel(m.X), 1);
wanted = p.heat.expansion_pK * reshape([m.X(:), m.Y(:)]', [], 1);
assert(norm(u - wanted) < 1e-6 * norm(wanted), 'uniform expansion is off by %.2g', norm(u - wanted) / norm(wanted));
heat = m.interpolate([0.05, -0.03])' * 10;
steady = m.conduction \ heat;
average = sum(m.capacity * steady) / sum(m.capacity(:));
balance = 10 / (2 * p.heat.cooling_Wpm2K * p.six.side_m^2);
assert(abs(average / balance - 1) < 1e-6, 'average %.4f K, balance %.4f K', average, balance);
end
