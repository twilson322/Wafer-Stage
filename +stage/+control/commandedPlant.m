function plant = commandedPlant(p)
%COMMANDEDPLANT The stage with both current loops closed and their voltages unlimited. Inputs are the two
%   current references, and two states are added for the current loops' integrators.
base = stage.model.plantMatrices(p);
wc = 2 * pi * p.currentLoop.bandwidth_Hz;
A = zeros(10);
B = zeros(10, 2);
A(1:8, 1:8) = base.A;
A(9, 5) = -1;
A(10, 8) = -1;
B(9, 1) = 1;
B(10, 2) = 1;
A(5, :) = A(5, :) + ([0, 0, 0, 0, -wc * p.lorentz.inductance_H, 0, 0, 0, wc * p.lorentz.resistance_ohm, 0]) / p.lorentz.inductance_H;
B(5, 1) = wc;
A(8, :) = A(8, :) + ([0, 0, 0, 0, 0, 0, 0, -wc * p.motor.inductance_H, 0, wc * p.motor.resistance_ohm]) / p.motor.inductance_H;
B(8, 2) = wc;
plant.A = A;
plant.B = B;
plant.C = [base.C, 0, 0];
plant.relative = [1, 0, 0, 0, 0, -1, 0, 0, 0, 0];
end
