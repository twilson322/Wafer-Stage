function result = loopResponse(parameters, frequencies_Hz)
%LOOPRESPONSE Open-loop response of the chuck's position loop with the plant sampled exactly, the
%   digital controller and its computation delay, while the carrier's own loop is closed.
controller = stage.control.controllerDesign(parameters);
plant = stage.control.commandedPlant(parameters);
period = controller.period;
n = size(plant.A, 1);
E = expm([plant.A, plant.B; zeros(2, n + 2)] * period);
Ad = E(1:n, 1:n);
Bd = E(1:n, n + 1:end);
result.frequency_Hz = frequencies_Hz;
result.loop = zeros(size(frequencies_Hz));
result.plant = zeros(size(frequencies_Hz));
for frequencyIndex = 1:numel(frequencies_Hz)
    z = exp(2i * pi * frequencies_Hz(frequencyIndex) * period);
    X = (z * eye(n) - Ad) \ Bd;
    chuck = plant.C * X;
    relative = plant.relative * X;
    follow = stage.control.sectionsResponse(controller.carrier, z) * ...
        z^(-controller.delaySamples) / parameters.motor.forceConstant_NpA;
    % The carrier's loop drives the motor from the chuck-to-carrier offset.
    motorPerLorentz = follow * relative(1) / (1 - follow * relative(2));
    result.plant(frequencyIndex) = chuck(1) + chuck(2) * motorPerLorentz;
    result.loop(frequencyIndex) = result.plant(frequencyIndex) * ...
        stage.control.sectionsResponse(controller.chuck, z) * z^(-controller.delaySamples) / ...
        parameters.lorentz.forceConstant_NpA;
end
end
