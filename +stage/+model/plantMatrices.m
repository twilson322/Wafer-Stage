function plant = plantMatrices(p)
%PLANTMATRICES Linear dynamics of the stage with its two amplifiers' voltages as inputs.
%   States are [chuck position; chuck velocity; mode deflection at the sensor; its rate; Lorentz current;
%   carrier position; carrier velocity; motor current]. Inputs are [Lorentz voltage; motor voltage;
%   disturbance force on the carrier]. The measured position is the chuck's rigid position plus the mode's
%   deflection. Lorentz back EMF follows the chuck's speed relative to the carrier.
w = 2 * pi * p.chuck.modeFrequency_Hz;
m = p.chuck.mass_kg;
M = p.carrier.mass_kg;
k = p.coupling.stiffness_Npm;
d = p.coupling.damping_Nspm;
Ks = p.lorentz.forceConstant_NpA;
Kl = p.motor.forceConstant_NpA;
chuckForce = [-k, -d, 0, 0, Ks, k, d, 0];
A = zeros(8);
A(1, 2) = 1;
A(2, :) = chuckForce / m;
A(3, 4) = 1;
A(4, :) = p.chuck.modeParticipation * chuckForce / m;
A(4, 3) = -w^2;
A(4, 4) = -2 * p.chuck.modeDamping * w;
A(5, [2, 5, 7]) = [-Ks, -p.lorentz.resistance_ohm, Ks] / p.lorentz.inductance_H;
A(6, 7) = 1;
A(7, :) = -chuckForce / M;
A(7, 6) = A(7, 6) - p.cable.stiffness_Npm / M;
A(7, 8) = Kl / M;
A(8, [7, 8]) = [-Kl, -p.motor.resistance_ohm] / p.motor.inductance_H;
plant.A = A;
plant.B = zeros(8, 3);
plant.B(5, 1) = 1 / p.lorentz.inductance_H;
plant.B(8, 2) = 1 / p.motor.inductance_H;
plant.B(7, 3) = 1 / M;
plant.C = [1, 0, 1, 0, 0, 0, 0, 0];
end
