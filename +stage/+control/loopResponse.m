function r = loopResponse(p, frequencies_Hz)
%LOOPRESPONSE Open-loop response of the chuck's position loop with the plant sampled exactly, the digital
%   controller and its computation delay, while the carrier's own loop is closed.
c = stage.control.controllerDesign(p);
plant = stage.control.commandedPlant(p);
T = c.period;
n = size(plant.A, 1);
E = expm([plant.A, plant.B; zeros(2, n + 2)] * T);
Ad = E(1:n, 1:n);
Bd = E(1:n, n + 1:end);
r.frequency_Hz = frequencies_Hz;
r.loop = zeros(size(frequencies_Hz));
r.plant = zeros(size(frequencies_Hz));
for k = 1:numel(frequencies_Hz)
    z = exp(2i * pi * frequencies_Hz(k) * T);
    X = (z * eye(n) - Ad) \ Bd;
    chuck = plant.C * X;
    relative = plant.relative * X;
    follow = stage.control.sectionsResponse(c.carrier, z) * z^(-c.delaySamples) / p.motor.forceConstant_NpA;
    % The carrier's loop drives the motor from the chuck-to-carrier offset.
    motorPerLorentz = follow * relative(1) / (1 - follow * relative(2));
    r.plant(k) = chuck(1) + chuck(2) * motorPerLorentz;
    r.loop(k) = r.plant(k) * stage.control.sectionsResponse(c.chuck, z) * z^(-c.delaySamples) / p.lorentz.forceConstant_NpA;
end
end
