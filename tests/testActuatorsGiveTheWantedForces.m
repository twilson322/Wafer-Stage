function testActuatorsGiveTheWantedForces()
%TESTACTUATORSGIVETHEWANTEDFORCES The eight actuator forces add up to exactly the six wanted forces
%   and torques, the sensors read a rigid motion back exactly, and wanted forces do not drive the
%   first mode.
parameters = stage.defaultParameters();
geometry = stage.chuck.geometry(parameters, stage.chuck.plateModes(parameters));
given = geometry.actuation * geometry.allocation;
assert(norm(given(1:6, :) - eye(6)) < 1e-10, 'the actuators miss the wanted forces');
assert(norm(geometry.toMotion * geometry.sensing(:, 1:6) - eye(6)) < 1e-10, ...
    'the sensors misread a rigid motion');
assert(max(abs(given(7, :))) < 1e-6, 'the first bending mode is driven');
end
