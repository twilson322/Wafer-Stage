function r = loopStudy(p)
%LOOPSTUDY The chuck loop's response, margins and sensitivity, and the plant's response measured by adding
%   sines to the chuck's current in the nonlinear simulation, compared with the analysis.
f = logspace(0, log10(0.998 * p.control.rate_Hz / 2), 1500);
computed = stage.control.loopResponse(p, f);
magnitude = abs(computed.loop);
r.frequency_Hz = f;
r.loop_dB = 20 * log10(magnitude);
crossing = find(magnitude(1:end - 1) >= 1 & magnitude(2:end) < 1);
r.crossings = numel(crossing);
r.crossover_Hz = f(crossing(1));
r.phaseMargin_deg = 180 + angle(computed.loop(crossing(1))) * 180 / pi;
L = computed.loop;
realAxis = find(imag(L(1:end - 1)) .* imag(L(2:end)) < 0 & real(L(1:end - 1)) < 0 & f(1:end - 1) > r.crossover_Hz);
r.gainMargin_dB = -20 * log10(max(abs(L(realAxis))));
sensitivity = abs(1 ./ (1 + L));
[peak, at] = max(sensitivity);
r.sensitivity_dB = 20 * log10(sensitivity);
r.sensitivityPeak_dB = 20 * log10(peak);
r.sensitivityPeak_Hz = f(at);
r.plant_mpA = abs(computed.plant);

sines = p.study.sineFrequencies_Hz;
r.sine_Hz = sines;
r.sinePlant_mpA = zeros(size(sines));
atSines = stage.control.loopResponse(p, sines);
r.sineComputed_mpA = abs(atSines.plant);
for k = 1:numel(sines)
    r.sinePlant_mpA(k) = stage.analysis.measurePlant(p, sines(k));
end
r.largestSineDifference = max(abs(r.sinePlant_mpA ./ r.sineComputed_mpA - 1));
end
