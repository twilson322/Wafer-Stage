function testRigidLineAndMode()
% The plant's response follows 1/(m w^2) between the carrier's coupling and the flexible mode, and
% peaks within 1 percent of the mode's set frequency.
parameters = stage.defaultParameters();
low = 60;
result = stage.control.loopResponse(parameters, low);
currentLoop = 1 / abs(1 + 1i * low / parameters.currentLoop.bandwidth_Hz);
rigid = parameters.lorentz.forceConstant_NpA / (parameters.chuck.mass_kg * (2 * pi * low)^2) * ...
    currentLoop;
assert(abs(abs(result.plant) / rigid - 1) < 0.02, 'response at %d Hz is %.3f of the rigid line', ...
    low, abs(result.plant) / rigid);
f = 650:0.25:750;
result = stage.control.loopResponse(parameters, f);
[~, peakIndex] = max(abs(result.plant));
assert(abs(f(peakIndex) / parameters.chuck.modeFrequency_Hz - 1) < 0.01, ...
    'mode found at %.2f Hz', f(peakIndex));
end
