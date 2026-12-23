function testComplianceFromStaticPush()
% The compliance behind the snap feedforward matches the mode's deflection under a steady force,
% read from the plant's own state equations.
parameters = stage.defaultParameters();
plant = stage.model.plantMatrices(parameters);
force = 100;
current = force / parameters.lorentz.forceConstant_NpA;
deflection = -plant.A(4, 5) * current / plant.A(4, 3);
expected = stage.model.chuckCompliance(parameters) * force;
assert(abs(deflection - expected) < 1e-9 * abs(expected), ...
    'deflection %.4g m, compliance predicts %.4g m', deflection, expected);
end
