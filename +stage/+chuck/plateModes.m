function plate = plateModes(parameters)
%PLATEMODES Bending modes of the free square chuck, from twelve-degree-of-freedom rectangular
%   Kirchhoff plate elements. Coordinates are measured from the plate's center, with the plate's
%   mass spread evenly. plate.frequency_radps and plate.shape(x, y), which returns one column per
%   mode shapeAt the given points, use modes scaled to a modal mass of 1 kg. The three rigid motions
%   are left out.
six = parameters.six;
elements = six.elements;
elementSide = six.side_m / elements;
D = six.youngModulus_Pa * six.thickness_m^3 / (12 * (1 - six.poissonRatio^2));
areal = parameters.chuck.mass_kg / six.side_m^2;
bend = D * [1, six.poissonRatio, 0; six.poissonRatio, 1, 0; 0, 0, (1 - six.poissonRatio) / 2];
C = zeros(12);
corners = [0, 0; elementSide, 0; elementSide, elementSide; 0, elementSide];
for modeIndex = 1:4
    [value, slopeX, slopeY] = polynomials(corners(modeIndex, 1), corners(modeIndex, 2));
    C(3 * modeIndex - 2:3 * modeIndex, :) = [value; slopeX; slopeY];
end
toCoefficients = inv(C);
[point, weight] = deal([-1, 1, -1, 1] .* sqrt(3 / 7 + [-2, -2, 2, 2] / 7 * sqrt(6 / 5)), ...
    [18 + sqrt(30), 18 + sqrt(30), 18 - sqrt(30), 18 - sqrt(30)] / 36);
[mass, stiffness] = deal(zeros(12));
for pointX = 1:4
    for pointY = 1:4
        x = (point(pointX) + 1) / 2 * elementSide;
        y = (point(pointY) + 1) / 2 * elementSide;
        pointWeight = weight(pointX) * weight(pointY) * elementSide^2 / 4;
        N = polynomials(x, y) * toCoefficients;
        B = curvatures(x, y) * toCoefficients;
        mass = mass + pointWeight * areal * (N' * N);
        stiffness = stiffness + pointWeight * (B' * bend * B);
    end
end
nodes = (elements + 1)^2;
[M, K] = deal(sparse(3 * nodes, 3 * nodes));
node = @(column, row) (row - 1) * (elements + 1) + column;
for row = 1:elements
    for column = 1:elements
        own = [node(column, row), node(column + 1, row), node(column + 1, row + 1), ...
            node(column, row + 1)];
        dof = reshape([3 * own - 2; 3 * own - 1; 3 * own], 1, []);
        M(dof, dof) = M(dof, dof) + mass;
        K(dof, dof) = K(dof, dof) + stiffness;
    end
end
[vectors, values] = eig(full(K + K') / 2, full(M + M') / 2);
[values, order] = sort(real(diag(values)));
kept = order(4:3 + six.modes);
vectors = real(vectors(:, kept));
vectors = vectors ./ sqrt(sum(vectors .* (M * vectors), 1));
plate.frequency_radps = sqrt(values(4:3 + six.modes));
plate.nodeShape = reshape(vectors(1:3:end, :), elements + 1, elements + 1, six.modes);
plate.shape = @(x, y) shapeAt(x, y);

    function values = shapeAt(x, y)
        x = x(:) + six.side_m / 2;
        y = y(:) + six.side_m / 2;
        values = zeros(numel(x), six.modes);
        for pointIndex = 1:numel(x)
            column = min(elements, floor(x(pointIndex) / elementSide) + 1);
            row = min(elements, floor(y(pointIndex) / elementSide) + 1);
            own = [node(column, row), node(column + 1, row), node(column + 1, row + 1), ...
                node(column, row + 1)];
            dof = reshape([3 * own - 2; 3 * own - 1; 3 * own], 1, []);
            values(pointIndex, :) = polynomials(x(pointIndex) - (column - 1) * elementSide, ...
                y(pointIndex) - (row - 1) * elementSide) * toCoefficients * vectors(dof, :);
        end
    end
end

function [value, slopeX, slopeY] = polynomials(x, y)
value = [1, x, y, x^2, x * y, y^2, x^3, x^2 * y, x * y^2, y^3, x^3 * y, x * y^3];
slopeX = [0, 1, 0, 2 * x, y, 0, 3 * x^2, 2 * x * y, y^2, 0, 3 * x^2 * y, y^3];
slopeY = [0, 0, 1, 0, x, 2 * y, 0, x^2, 2 * x * y, 3 * y^2, x^3, 3 * x * y^2];
end

function B = curvatures(x, y)
B = [0, 0, 0, 2, 0, 0, 6 * x, 2 * y, 0, 0, 6 * x * y, 0; 0, 0, 0, 0, 0, 2, 0, 0, 2 * x, 6 * y, ...
    0, 6 * x * y; ...
    0, 0, 0, 0, 2, 0, 0, 4 * x, 4 * y, 0, 6 * x^2, 6 * y^2];
end
