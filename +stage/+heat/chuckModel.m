function m = chuckModel(p)
%CHUCKMODEL The chuck as a square of four-node finite elements for heat conduction and in-plane expansion.
%   m.capacity, m.conduction: temperature equations, capacity * dT/dt + conduction * T = heat (T above the
%   surroundings). m.expand maps nodal temperatures to nodal displacements [x; y] of the free chuck, with
%   its mean motion and rotation removed. m.interpolate(points) gives the rows that read a nodal field at
%   points (n by 2, measured from the center), which also spread a point heat source over its element.
c = p.six;
h_ = p.heat;
n = h_.elements;
a = c.side_m / n;
t = c.thickness_m;
nodes = (n + 1)^2;
node = @(i, j) (j - 1) * (n + 1) + i;
E = c.youngModulus_Pa;
nu = c.poissonRatio;
D = E / (1 - nu^2) * [1, nu, 0; nu, 1, 0; 0, 0, (1 - nu) / 2];
[capacity, conduction] = deal(zeros(4));
stiffness = zeros(8);
load_ = zeros(8, 4);
g = [-1, 1] / sqrt(3);
for x = g
    for y = g
        N = [(1 - x) * (1 - y), (1 + x) * (1 - y), (1 + x) * (1 + y), (1 - x) * (1 + y)] / 4;
        G = [-(1 - y), 1 - y, 1 + y, -(1 + y); -(1 - x), -(1 + x), 1 + x, 1 - x] / 4 * 2 / a;
        w = a^2 / 4;
        capacity = capacity + w * t * h_.density_kgpm3 * h_.capacity_JpkgK * (N' * N);
        conduction = conduction + w * (t * h_.conductivity_WpmK * (G' * G) + 2 * h_.cooling_Wpm2K * (N' * N));
        B = zeros(3, 8);
        B(1, 1:2:end) = G(1, :);
        B(2, 2:2:end) = G(2, :);
        B(3, 1:2:end) = G(2, :);
        B(3, 2:2:end) = G(1, :);
        stiffness = stiffness + w * t * (B' * D * B);
        load_ = load_ + w * t * (B' * D * [1; 1; 0]) * h_.expansion_pK * N;
    end
end
[C, H] = deal(sparse(nodes, nodes));
K = sparse(2 * nodes, 2 * nodes);
F = sparse(2 * nodes, nodes);
for j = 1:n
    for i = 1:n
        own = [node(i, j), node(i + 1, j), node(i + 1, j + 1), node(i, j + 1)];
        both = reshape([2 * own - 1; 2 * own], 1, []);
        C(own, own) = C(own, own) + capacity;
        H(own, own) = H(own, own) + conduction;
        K(both, both) = K(both, both) + stiffness;
        F(both, own) = F(both, own) + load_;
    end
end
[X, Y] = ndgrid(linspace(-c.side_m / 2, c.side_m / 2, n + 1));
rigid = zeros(2 * nodes, 3);
rigid(1:2:end, 1) = 1;
rigid(2:2:end, 2) = 1;
rigid(1:2:end, 3) = -Y(:);
rigid(2:2:end, 3) = X(:);
rigid = rigid ./ sqrt(sum(rigid.^2, 1));
% Holding the three rigid motions at zero makes the free chuck's equations solvable.
solution = [K / E, sparse(rigid); sparse(rigid'), sparse(3, 3)] \ [full(F) / E; zeros(3, nodes)];
m.capacity = C;
m.conduction = H;
m.expand = solution(1:2 * nodes, :);
m.X = X;
m.Y = Y;
m.interpolate = @interpolate;

    function rows = interpolate(points)
        rows = zeros(size(points, 1), nodes);
        for q = 1:size(points, 1)
            s = (points(q, :) + c.side_m / 2) / a;
            i_ = min(n, max(1, floor(s) + 1));
            r = s - (i_ - 1);
            own_ = [node(i_(1), i_(2)), node(i_(1) + 1, i_(2)), node(i_(1) + 1, i_(2) + 1), node(i_(1), i_(2) + 1)];
            rows(q, own_) = [(1 - r(1)) * (1 - r(2)), r(1) * (1 - r(2)), r(1) * r(2), (1 - r(1)) * r(2)];
        end
    end
end
