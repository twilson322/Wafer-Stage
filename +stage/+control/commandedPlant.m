function plant = commandedPlant(parameters)
%COMMANDEDPLANT The stage with both current loops closed and their voltages unlimited. Inputs are
%   the two current references, and two states are added for the current loops' integrators.
base = stage.model.plantMatrices(parameters);
crossover_radps = 2 * pi * parameters.currentLoop.bandwidth_Hz;
A = zeros(10);
B = zeros(10, 2);
A(1:8, 1:8) = base.A;
A(9, 5) = -1;
A(10, 8) = -1;
B(9, 1) = 1;
B(10, 2) = 1;
A(5, :) = A(5, :) + ...
    ([0, 0, 0, 0, -crossover_radps * parameters.lorentz.inductance_H, 0, 0, 0, ...
    crossover_radps * parameters.lorentz.resistance_ohm, 0]) / parameters.lorentz.inductance_H;
B(5, 1) = crossover_radps;
A(8, :) = A(8, :) + ...
    ([0, 0, 0, 0, 0, 0, 0, -crossover_radps * parameters.motor.inductance_H, 0, ...
    crossover_radps * parameters.motor.resistance_ohm]) / parameters.motor.inductance_H;
B(8, 2) = crossover_radps;
plant.A = A;
plant.B = B;
plant.C = [base.C, 0, 0];
plant.relative = [1, 0, 0, 0, 0, -1, 0, 0, 0, 0];
end
