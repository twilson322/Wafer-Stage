function magnitude = measurePlant(parameters, frequency_Hz)
%MEASUREPLANT Ratio of measured position to total chuck current command (m/A) at one frequency, from
%   a sine added to the command in the nonlinear simulation. Both ends are correlated with the sine
%   over a whole number of its periods once the transient has died away.
options = stage.sim.scanOptions(0, 0);
options.noise = false;
options.injection = struct('frequency_Hz', frequency_Hz, 'amplitude_A', 0.05);
out = stage.sim.simulateScan(parameters, options);
T = 1 / parameters.control.rate_Hz;
periods = floor(0.2 * frequency_Hz);
window = round(periods / frequency_Hz / T);
time = out.time_s(end - window + 1:end);
basis = exp(-2i * pi * frequency_Hz * time);
total = out.command_A(end - window + 1:end) + 0.05 * sin(2 * pi * frequency_Hz * time);
position = out.measured_m(end - window + 1:end);
magnitude = abs(sum((position - mean(position)) .* basis)) / ...
    abs(sum((total - mean(total)) .* basis));
end
