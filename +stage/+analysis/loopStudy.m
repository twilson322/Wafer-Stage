function result = loopStudy(parameters)
%LOOPSTUDY The chuck loop's response, margins and sensitivity, and the plant's response measured by
%   adding sines to the chuck's current in the nonlinear simulation, compared with the analysis.
f = logspace(0, log10(0.998 * parameters.control.rate_Hz / 2), 1500);
computed = stage.control.loopResponse(parameters, f);
magnitude = abs(computed.loop);
result.frequency_Hz = f;
result.loop_dB = 20 * log10(magnitude);
crossing = find(magnitude(1:end - 1) >= 1 & magnitude(2:end) < 1);
result.crossings = numel(crossing);
result.crossover_Hz = f(crossing(1));
result.phaseMargin_deg = 180 + angle(computed.loop(crossing(1))) * 180 / pi;
loop = computed.loop;
realAxis = find(imag(loop(1:end - 1)) .* imag(loop(2:end)) < 0 & real(loop(1:end - 1)) < 0 & ...
    f(1:end - 1) > result.crossover_Hz);
result.gainMargin_dB = -20 * log10(max(abs(loop(realAxis))));
sensitivity = abs(1 ./ (1 + loop));
[peak, peakIndex] = max(sensitivity);
result.sensitivity_dB = 20 * log10(sensitivity);
result.sensitivityPeak_dB = 20 * log10(peak);
result.sensitivityPeak_Hz = f(peakIndex);
result.plant_mpA = abs(computed.plant);

sines = parameters.study.sineFrequencies_Hz;
result.sine_Hz = sines;
result.sinePlant_mpA = zeros(size(sines));
atSines = stage.control.loopResponse(parameters, sines);
result.sineComputed_mpA = abs(atSines.plant);
for sineIndex = 1:numel(sines)
    result.sinePlant_mpA(sineIndex) = stage.analysis.measurePlant(parameters, sines(sineIndex));
end
result.largestSineDifference = max(abs(result.sinePlant_mpA ./ result.sineComputed_mpA - 1));
end
