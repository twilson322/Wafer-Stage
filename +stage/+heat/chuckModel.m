function model = chuckModel(parameters)
%CHUCKMODEL The chuck as a square of four-node finite elements for heat conduction and in-plane
%   expansion. model.capacity, model.conduction: temperature equations, capacity * dT/dt +
%   conduction * T = heat (T above the surroundings). model.expand maps nodal temperatures to nodal
%   displacements [x; y] of the free chuck, with its mean motion and rotation removed.
%   model.interpolate(points) gives the rows that read a nodal field at points (n by 2, measured
%   from the center), which also spread a point heat source over its element.
six = parameters.six;
heat = parameters.heat;
elements = heat.elements;
elementSide = six.side_m / elements;
thickness = six.thickness_m;
nodes = (elements + 1)^2;
node = @(column, row) (row - 1) * (elements + 1) + column;
youngModulus = six.youngModulus_Pa;
poissonRatio = six.poissonRatio;
D = youngModulus / (1 - poissonRatio^2) * [1, poissonRatio, 0;
    poissonRatio, 1, 0;
    0, 0, (1 - poissonRatio) / 2];
[capacity, conduction] = deal(zeros(4));
stiffness = zeros(8);
load_ = zeros(8, 4);
gauss = [-1, 1] / sqrt(3);
for x = gauss
    for y = gauss
        N = [(1 - x) * (1 - y), (1 + x) * (1 - y), (1 + x) * (1 + y), (1 - x) * (1 + y)] / 4;
        G = [-(1 - y), 1 - y, 1 + y, -(1 + y);
            -(1 - x), -(1 + x), 1 + x, 1 - x] / 4 * 2 / elementSide;
        pointWeight = elementSide^2 / 4;
        capacity = capacity + pointWeight * thickness * heat.density_kgpm3 * ...
            heat.capacity_JpkgK * (N' * N);
        conduction = conduction + pointWeight * ...
            (thickness * heat.conductivity_WpmK * (G' * G) + 2 * heat.cooling_Wpm2K * (N' * N));
        B = zeros(3, 8);
        B(1, 1:2:end) = G(1, :);
        B(2, 2:2:end) = G(2, :);
        B(3, 1:2:end) = G(2, :);
        B(3, 2:2:end) = G(1, :);
        stiffness = stiffness + pointWeight * thickness * (B' * D * B);
        load_ = load_ + pointWeight * thickness * (B' * D * [1; 1; 0]) * heat.expansion_pK * N;
    end
end
[C, H] = deal(sparse(nodes, nodes));
K = sparse(2 * nodes, 2 * nodes);
F = sparse(2 * nodes, nodes);
for row = 1:elements
    for column = 1:elements
        own = [node(column, row), node(column + 1, row), node(column + 1, row + 1), ...
            node(column, row + 1)];
        both = reshape([2 * own - 1; 2 * own], 1, []);
        C(own, own) = C(own, own) + capacity;
        H(own, own) = H(own, own) + conduction;
        K(both, both) = K(both, both) + stiffness;
        F(both, own) = F(both, own) + load_;
    end
end
[X, Y] = ndgrid(linspace(-six.side_m / 2, six.side_m / 2, elements + 1));
rigid = zeros(2 * nodes, 3);
rigid(1:2:end, 1) = 1;
rigid(2:2:end, 2) = 1;
rigid(1:2:end, 3) = -Y(:);
rigid(2:2:end, 3) = X(:);
rigid = rigid ./ sqrt(sum(rigid.^2, 1));
% Holding the three rigid motions at zero makes the free chuck's equations solvable.
solution = [K / youngModulus, sparse(rigid);
    sparse(rigid'), sparse(3, 3)] \ [full(F) / youngModulus;
    zeros(3, nodes)];
model.capacity = C;
model.conduction = H;
model.expand = solution(1:2 * nodes, :);
model.X = X;
model.Y = Y;
model.interpolate = @interpolate;

    function rows = interpolate(points)
        rows = zeros(size(points, 1), nodes);
        for pointIndex = 1:size(points, 1)
            position = (points(pointIndex, :) + six.side_m / 2) / elementSide;
            cell = min(elements, max(1, floor(position) + 1));
            local = position - (cell - 1);
            own_ = [node(cell(1), cell(2)), node(cell(1) + 1, cell(2)), ...
                node(cell(1) + 1, cell(2) + 1), node(cell(1), cell(2) + 1)];
            rows(pointIndex, own_) = [(1 - local(1)) * (1 - local(2)), ...
                local(1) * (1 - local(2)), local(1) * local(2), (1 - local(1)) * local(2)];
        end
    end
end
