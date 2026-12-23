function acceleration = frameAcceleration(parameters, samples, period)
%FRAMEACCELERATION Three directions of the lens frame's acceleration (m/s^2) from floor vibration
%   that has the same RMS velocity in every third-octave band, after the isolation mounts. Uses the
%   randn state.
floorParameters = parameters.floor;
centers = floorParameters.band_Hz(1) * ...
    2.^(0:1 / 3:log2(floorParameters.band_Hz(2) / floorParameters.band_Hz(1)));
time = (0:samples - 1) * period;
ratio = centers / floorParameters.isolation_Hz;
passed = sqrt((1 + (2 * floorParameters.isolationDamping * ratio).^2) ./ ...
    ((1 - ratio.^2).^2 + (2 * floorParameters.isolationDamping * ratio).^2));
amplitude = sqrt(2) * floorParameters.velocity_mps * 2 * pi * centers .* passed;
acceleration = zeros(3, samples);
for direction = 1:3
    phase = 2 * pi * mod(cumsum(abs(randn(1, numel(centers))) + 0.37), 1);
    acceleration(direction, :) = amplitude * sin(2 * pi * centers' * time + phase');
end
end
