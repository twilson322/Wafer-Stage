function testPlateModesMatchTheory()
%TESTPLATEMODESMATCHTHEORY The chuck's first four bending frequencies match the published ones of a free
%   square plate with a Poisson ratio of 0.3 (Leissa) within 1%, and its modes carry no rigid motion.
p = stage.defaultParameters();
c = p.six;
plate = stage.chuck.plateModes(p);
D = c.youngModulus_Pa * c.thickness_m^3 / (12 * (1 - c.poissonRatio^2));
number = plate.frequency_radps(1:4)' * c.side_m^2 * sqrt(p.chuck.mass_kg / c.side_m^2 / D);
published = [13.47, 19.60, 24.27, 34.80];
assert(max(abs(number ./ published - 1)) < 0.01, 'found %s, published %s', mat2str(number, 4), mat2str(published));
grid = linspace(-0.5, 0.5, 41) * c.side_m;
[X, Y] = ndgrid(grid, grid);
weight = kron([0.5, ones(1, 39), 0.5], [0.5, ones(1, 39), 0.5])';
shape = plate.shape(X(:), Y(:));
rigid = [ones(numel(X), 1), X(:), Y(:)];
share = abs(rigid' * (weight .* shape)) ./ (sqrt(sum(weight .* rigid.^2, 1))' * sqrt(sum(weight .* shape.^2, 1)));
assert(max(share(:)) < 0.01, 'a mode carries rigid motion (%.3f)', max(share(:)));
end
