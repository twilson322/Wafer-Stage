function design = controllerDesign(parameters)
%CONTROLLERDESIGN Both feedback controllers as cascades of digital second-order sections, and the
%   feedforward gains. Each controller is a PID with its phase lead centered on its crossover, and
%   the chuck's adds a notch at the flexible mode. Sections are rows [b0 b1 b2 a1 a2], from the
%   bilinear transform matched at the section's own frequency.
T = 1 / parameters.control.rate_Hz;
design.period = T;
design.delaySamples = parameters.control.delaySamples;
design.chuck = [pidSections(parameters.chuck.mass_kg, parameters.control.chuckCrossover_Hz, ...
    parameters, T);
    notchSection(parameters.chuck.modeFrequency_Hz, parameters, T)];
design.carrier = pidSections(parameters.carrier.mass_kg, parameters.control.carrierCrossover_Hz, ...
    parameters, T);
design.massFeedforward = parameters.chuck.mass_kg;
currentLag = 1 / (2 * pi * parameters.currentLoop.bandwidth_Hz);
% Sending the command early cancels the actuator path's delay but leaves a second-order remainder,
% which acts on the acceleration feedforward like extra snap and is taken off here.
pathSnap = parameters.chuck.mass_kg * (currentLag^2 / 2 + T^2 / 24);
design.snapFeedforward = -parameters.chuck.mass_kg^2 * stage.model.chuckCompliance(parameters) - ...
    pathSnap;
design.pathSnapShare = pathSnap / ...
    (-parameters.chuck.mass_kg^2 * stage.model.chuckCompliance(parameters));
% Command to force takes the computation delay, half a sample of hold and the current loop's lag.
% The setpoint is known in advance, so the feedforward is sent early by that much.
design.feedforwardLead = (design.delaySamples + 0.5) * T + currentLag;
end

function sections = pidSections(mass, crossover_Hz, parameters, T)
crossover_radps = 2 * pi * crossover_Hz;
integral_radps = parameters.control.integralShare * crossover_radps;
zero_radps = crossover_radps / parameters.control.leadSpan;
pole_radps = crossover_radps * parameters.control.leadSpan;
shape = @(s) (1 + integral_radps / s) * (s / zero_radps + 1) / (s / pole_radps + 1);
gain = mass * crossover_radps^2 / abs(shape(1i * crossover_radps));
integral = bilinearSection([0, 1, integral_radps], [0, 1, 0], crossover_radps, T);
lead = bilinearSection([0, 1 / zero_radps, 1], [0, 1 / pole_radps, 1], crossover_radps, T);
integral(1:3) = gain * integral(1:3);
sections = [integral; lead];
end

function section = notchSection(frequency_Hz, parameters, T)
center_radps = 2 * pi * frequency_Hz;
width = parameters.control.notchWidth;
section = bilinearSection([1 / center_radps^2, ...
    2 * width * parameters.control.notchDepth / center_radps, 1], ...
    [1 / center_radps^2, 2 * width / center_radps, 1], center_radps, T);
end

function section = bilinearSection(num, den, matched_radps, T)
warp = matched_radps / tan(matched_radps * T / 2);
toDigital = @(coefficients) [coefficients(1) * warp^2 + coefficients(2) * warp + ...
    coefficients(3), 2 * coefficients(3) - 2 * coefficients(1) * warp^2, ...
    coefficients(1) * warp^2 - coefficients(2) * warp + coefficients(3)];
numerator = toDigital(num);
denominator = toDigital(den);
section = [numerator, denominator(2:3)] / denominator(1);
end
