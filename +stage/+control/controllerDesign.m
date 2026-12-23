function c = controllerDesign(p)
%CONTROLLERDESIGN Both feedback controllers as cascades of digital second-order sections, and the
%   feedforward gains. Each controller is a PID with its phase lead centered on its crossover, and the
%   chuck's adds a notch at the flexible mode. Sections are rows [b0 b1 b2 a1 a2], from the bilinear
%   transform matched at the section's own frequency.
T = 1 / p.control.rate_Hz;
c.period = T;
c.delaySamples = p.control.delaySamples;
c.chuck = [pidSections(p.chuck.mass_kg, p.control.chuckCrossover_Hz, p, T); notchSection(p.chuck.modeFrequency_Hz, p, T)];
c.carrier = pidSections(p.carrier.mass_kg, p.control.carrierCrossover_Hz, p, T);
c.massFeedforward = p.chuck.mass_kg;
currentLag = 1 / (2 * pi * p.currentLoop.bandwidth_Hz);
% Sending the command early cancels the actuator path's delay but leaves a second-order remainder, which acts
% on the acceleration feedforward like extra snap and is taken off here.
pathSnap = p.chuck.mass_kg * (currentLag^2 / 2 + T^2 / 24);
c.snapFeedforward = -p.chuck.mass_kg^2 * stage.model.chuckCompliance(p) - pathSnap;
c.pathSnapShare = pathSnap / (-p.chuck.mass_kg^2 * stage.model.chuckCompliance(p));
% Command to force takes the computation delay, half a sample of hold and the current loop's lag. The
% setpoint is known in advance, so the feedforward is sent early by that much.
c.feedforwardLead = (c.delaySamples + 0.5) * T + currentLag;
end

function sections = pidSections(mass, crossover_Hz, p, T)
wc = 2 * pi * crossover_Hz;
wi = p.control.integralShare * wc;
wz = wc / p.control.leadSpan;
wp = wc * p.control.leadSpan;
shape = @(s) (1 + wi / s) * (s / wz + 1) / (s / wp + 1);
gain = mass * wc^2 / abs(shape(1i * wc));
integral = bilinearSection([0, 1, wi], [0, 1, 0], wc, T);
lead = bilinearSection([0, 1 / wz, 1], [0, 1 / wp, 1], wc, T);
integral(1:3) = gain * integral(1:3);
sections = [integral; lead];
end

function section = notchSection(frequency_Hz, p, T)
w = 2 * pi * frequency_Hz;
width = p.control.notchWidth;
section = bilinearSection([1 / w^2, 2 * width * p.control.notchDepth / w, 1], [1 / w^2, 2 * width / w, 1], w, T);
end

function section = bilinearSection(num, den, matched_radps, T)
g = matched_radps / tan(matched_radps * T / 2);
toDigital = @(c) [c(1) * g^2 + c(2) * g + c(3), 2 * c(3) - 2 * c(1) * g^2, c(1) * g^2 - c(2) * g + c(3)];
b = toDigital(num);
a = toDigital(den);
section = [b, a(2:3)] / a(1);
end
