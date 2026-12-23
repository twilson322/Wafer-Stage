function radius = loopEigenvalue(sys, sections, g, p)
%LOOPEIGENVALUE Largest eigenvalue magnitude of the six closed loops together, with the computation delay.
n = size(sys.A, 1);
[Ac, Bc, Cc, Dc] = stage.chuck.controllerSystem(sections);
m = size(Ac, 1);
d = 8 * p.control.delaySamples;
S = g.toMotion * sys.C;
closed = zeros(n + m + d);
closed(1:n, 1:n) = sys.A;
closed(n + (1:m), 1:n) = -Bc * S;
closed(n + (1:m), n + (1:m)) = Ac;
output = [-g.allocation * Dc * S, g.allocation * Cc];
closed(1:n, n + m + (d - 7:d)) = sys.B;
closed(n + m + (1:8), 1:n + m) = output;
if d > 8
    closed(n + m + (9:d), n + m + (1:d - 8)) = eye(d - 8);
end
values = eig(closed);
% First-order terms written as second-order sections carry a pole at -1 that their own zero cancels.
radius = max(abs(values(abs(values + 1) > 1e-6)));
end
