function radius = loopEigenvalue(sys, sections, geometry, parameters)
%LOOPEIGENVALUE Largest eigenvalue magnitude of the six closed loops together, with the computation
%delay.
n = size(sys.A, 1);
[Ac, Bc, Cc, Dc] = stage.chuck.controllerSystem(sections);
controllerStates = size(Ac, 1);
delayStates = 8 * parameters.control.delaySamples;
S = geometry.toMotion * sys.C;
closed = zeros(n + controllerStates + delayStates);
closed(1:n, 1:n) = sys.A;
closed(n + (1:controllerStates), 1:n) = -Bc * S;
closed(n + (1:controllerStates), n + (1:controllerStates)) = Ac;
output = [-geometry.allocation * Dc * S, geometry.allocation * Cc];
closed(1:n, n + controllerStates + (delayStates - 7:delayStates)) = sys.B;
closed(n + controllerStates + (1:8), 1:n + controllerStates) = output;
if delayStates > 8
    closed(n + controllerStates + (9:delayStates), ...
        n + controllerStates + (1:delayStates - 8)) = eye(delayStates - 8);
end
values = eig(closed);
% First-order terms written as second-order sections carry a pole at -1 that their own zero cancels.
radius = max(abs(values(abs(values + 1) > 1e-6)));
end
