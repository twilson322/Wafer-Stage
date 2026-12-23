function testRigidLineAndMode()
% The plant's response follows 1/(m w^2) between the carrier's coupling and the flexible mode, and peaks
% within 1 percent of the mode's set frequency.
p = stage.defaultParameters();
low = 60;
r = stage.control.loopResponse(p, low);
currentLoop = 1 / abs(1 + 1i * low / p.currentLoop.bandwidth_Hz);
rigid = p.lorentz.forceConstant_NpA / (p.chuck.mass_kg * (2 * pi * low)^2) * currentLoop;
assert(abs(abs(r.plant) / rigid - 1) < 0.02, 'response at %d Hz is %.3f of the rigid line', low, abs(r.plant) / rigid);
f = 650:0.25:750;
r = stage.control.loopResponse(p, f);
[~, k] = max(abs(r.plant));
assert(abs(f(k) / p.chuck.modeFrequency_Hz - 1) < 0.01, 'mode found at %.2f Hz', f(k));
end
