function trials = learn(parameters, model, count)
%LEARN Repeats the scan and updates the learned forces after each one: next = Q * (learned - gain *
%   inverse model * measured motion), all in the frequency domain over the whole pass, so Q delays
%   nothing. The inverse model is each direction's own rigid mass with its controller, with the mass
%   wrong by parameters.learning.modelError. Q removes everything above
%   parameters.learning.bandwidth_Hz.
n = 2^nextpow2(2 * model.samples);
period = model.sys.period;
frequency = (0:n - 1) / (n * period);
frequency(frequency > 0.5 / period) = frequency(frequency > 0.5 / period) - 1 / period;
keep = 1 ./ (1 + (frequency / parameters.learning.bandwidth_Hz).^8);
z = exp(2i * pi * frequency * period);
s = 2i * pi * frequency;
lead = exp(s * ((parameters.control.delaySamples + 0.5) * period + ...
    1 / (2 * pi * parameters.currentLoop.bandwidth_Hz)));
inverse = zeros(6, n);
for axisIndex = 1:6
    feedback = stage.control.sectionsResponse(model.sections{axisIndex}, ...
        z + (abs(z - 1) < 1e-9) * 1e-3);
    inverse(axisIndex, :) = parameters.learning.modelError * model.geometry.inertia(axisIndex) * ...
        s.^2 .* lead + feedback;
end
learned = [];
previous = zeros(6, n);
for trial = 1:count
    out = stage.chuck.simulateScan(parameters, model, ...
        struct('learned', learned, 'noise', true, 'seed', trial));
    result = stage.chuck.imagingError(out, model);
    result.error_m = out.error_m;
    trials(trial) = result; %#ok<AGROW>
    motion = [out.motion, zeros(6, n - model.samples)];
    spectrum = fft(motion, [], 2);
    previous = keep .* (previous - parameters.learning.gain * inverse .* spectrum);
    correction = real(ifft(previous, [], 2));
    learned = correction(:, 1:model.samples);
end
end
