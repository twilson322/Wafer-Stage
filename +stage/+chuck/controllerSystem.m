function [A, B, C, D] = controllerSystem(sections)
%CONTROLLERSYSTEM Six cascades of second-order sections, in transposed direct form, as one
%   state-space system from the six errors to the six wanted forces and torques.
[A, B, C, D] = deal([]);
for axisIndex = 1:6
    [a, b, c, d] = deal([], zeros(0, 1), zeros(1, 0), 1);
    for row = sections{axisIndex}'
        sectionA = [-row(4), 1; -row(5), 0];
        sectionB = [row(2) - row(4) * row(1); row(3) - row(5) * row(1)];
        a = [a, zeros(size(a, 1), 2); sectionB * c, sectionA];
        b = [b; sectionB * d];
        c = [row(1) * c, 1, 0];
        d = row(1) * d;
    end
    A = blkdiag(A, a);
    B = blkdiag(B, b);
    C = blkdiag(C, c);
    D = blkdiag(D, d);
end
end
