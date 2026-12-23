function plate = plateModes(p)
%PLATEMODES Bending modes of the free square chuck, from twelve-degree-of-freedom rectangular Kirchhoff
%   plate elements. Coordinates are measured from the plate's center, with the plate's mass spread evenly.
%   plate.frequency_radps and plate.shape(x, y), which returns one column per mode at the given points, use
%   modes scaled to a modal mass of 1 kg. The three rigid motions are left out.
c = p.six;
n = c.elements;
h = c.side_m / n;
D = c.youngModulus_Pa * c.thickness_m^3 / (12 * (1 - c.poissonRatio^2));
areal = p.chuck.mass_kg / c.side_m^2;
bend = D * [1, c.poissonRatio, 0; c.poissonRatio, 1, 0; 0, 0, (1 - c.poissonRatio) / 2];
C = zeros(12);
corners = [0, 0; h, 0; h, h; 0, h];
for k = 1:4
    [value, slopeX, slopeY] = polynomials(corners(k, 1), corners(k, 2));
    C(3 * k - 2:3 * k, :) = [value; slopeX; slopeY];
end
toCoefficients = inv(C);
[point, weight] = deal([-1, 1, -1, 1] .* sqrt(3 / 7 + [-2, -2, 2, 2] / 7 * sqrt(6 / 5)), [18 + sqrt(30), 18 + sqrt(30), 18 - sqrt(30), 18 - sqrt(30)] / 36);
[mass, stiffness] = deal(zeros(12));
for a = 1:4
    for b = 1:4
        x = (point(a) + 1) / 2 * h;
        y = (point(b) + 1) / 2 * h;
        w = weight(a) * weight(b) * h^2 / 4;
        N = polynomials(x, y) * toCoefficients;
        B = curvatures(x, y) * toCoefficients;
        mass = mass + w * areal * (N' * N);
        stiffness = stiffness + w * (B' * bend * B);
    end
end
nodes = (n + 1)^2;
[M, K] = deal(sparse(3 * nodes, 3 * nodes));
node = @(i, j) (j - 1) * (n + 1) + i;
for j = 1:n
    for i = 1:n
        own = [node(i, j), node(i + 1, j), node(i + 1, j + 1), node(i, j + 1)];
        dof = reshape([3 * own - 2; 3 * own - 1; 3 * own], 1, []);
        M(dof, dof) = M(dof, dof) + mass;
        K(dof, dof) = K(dof, dof) + stiffness;
    end
end
[vectors, values] = eig(full(K + K') / 2, full(M + M') / 2);
[values, order] = sort(real(diag(values)));
kept = order(4:3 + c.modes);
vectors = real(vectors(:, kept));
vectors = vectors ./ sqrt(sum(vectors .* (M * vectors), 1));
plate.frequency_radps = sqrt(values(4:3 + c.modes));
plate.nodeShape = reshape(vectors(1:3:end, :), n + 1, n + 1, c.modes);
plate.shape = @(x, y) at(x, y);

    function values = at(x, y)
        x = x(:) + c.side_m / 2;
        y = y(:) + c.side_m / 2;
        values = zeros(numel(x), c.modes);
        for q = 1:numel(x)
            i = min(n, floor(x(q) / h) + 1);
            j = min(n, floor(y(q) / h) + 1);
            own = [node(i, j), node(i + 1, j), node(i + 1, j + 1), node(i, j + 1)];
            dof = reshape([3 * own - 2; 3 * own - 1; 3 * own], 1, []);
            values(q, :) = polynomials(x(q) - (i - 1) * h, y(q) - (j - 1) * h) * toCoefficients * vectors(dof, :);
        end
    end
end

function [value, slopeX, slopeY] = polynomials(x, y)
value = [1, x, y, x^2, x * y, y^2, x^3, x^2 * y, x * y^2, y^3, x^3 * y, x * y^3];
slopeX = [0, 1, 0, 2 * x, y, 0, 3 * x^2, 2 * x * y, y^2, 0, 3 * x^2 * y, y^3];
slopeY = [0, 0, 1, 0, x, 2 * y, 0, x^2, 2 * x * y, 3 * y^2, x^3, 3 * x * y^2];
end

function B = curvatures(x, y)
B = [0, 0, 0, 2, 0, 0, 6 * x, 2 * y, 0, 0, 6 * x * y, 0; 0, 0, 0, 0, 0, 2, 0, 0, 2 * x, 6 * y, 0, 6 * x * y; ...
    0, 0, 0, 0, 2, 0, 0, 4 * x, 4 * y, 0, 6 * x^2, 6 * y^2];
end
