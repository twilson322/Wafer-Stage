function plant = plantMatrices(parameters)
%PLANTMATRICES Linear dynamics of the stage with its two amplifiers' voltages as inputs. States are
%   [chuck position; chuck velocity; mode deflection at the sensor; its rate; Lorentz current;
%   carrier position; carrier velocity; motor current]. Inputs are [Lorentz voltage; motor voltage;
%   disturbance force on the carrier]. The measured position is the chuck's rigid position plus the
%   mode's deflection. Lorentz back EMF follows the chuck's speed relative to the carrier.
mode_radps = 2 * pi * parameters.chuck.modeFrequency_Hz;
massParameters = parameters.chuck.mass_kg;
mass = parameters.carrier.mass_kg;
stiffness = parameters.coupling.stiffness_Npm;
damping = parameters.coupling.damping_Nspm;
forceConstantParameters = parameters.lorentz.forceConstant_NpA;
forceConstant = parameters.motor.forceConstant_NpA;
chuckForce = [-stiffness, -damping, 0, 0, forceConstantParameters, stiffness, damping, 0];
A = zeros(8);
A(1, 2) = 1;
A(2, :) = chuckForce / massParameters;
A(3, 4) = 1;
A(4, :) = parameters.chuck.modeParticipation * chuckForce / massParameters;
A(4, 3) = -mode_radps^2;
A(4, 4) = -2 * parameters.chuck.modeDamping * mode_radps;
A(5, [2, 5, 7]) = [-forceConstantParameters, -parameters.lorentz.resistance_ohm, ...
    forceConstantParameters] / parameters.lorentz.inductance_H;
A(6, 7) = 1;
A(7, :) = -chuckForce / mass;
A(7, 6) = A(7, 6) - parameters.cable.stiffness_Npm / mass;
A(7, 8) = forceConstant / mass;
A(8, [7, 8]) = [-forceConstant, -parameters.motor.resistance_ohm] / parameters.motor.inductance_H;
plant.A = A;
plant.B = zeros(8, 3);
plant.B(5, 1) = 1 / parameters.lorentz.inductance_H;
plant.B(8, 2) = 1 / parameters.motor.inductance_H;
plant.B(7, 3) = 1 / mass;
plant.C = [1, 0, 1, 0, 0, 0, 0, 0];
end
