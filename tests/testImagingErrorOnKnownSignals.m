function testImagingErrorOnKnownSignals()
% A constant error is all moving average. A sine with whole periods inside the slit time is all
% moving standard deviation, at its amplitude over the square root of two.
parameters = stage.defaultParameters();
times = stage.model.setpointTimes(parameters);
time = (0:1 / parameters.control.rate_Hz:times.finish).';
errors = stage.analysis.imagingError(struct('error_m', 3e-9 * ones(size(time))), parameters);
assert(abs(errors.worstAverage_m - 3e-9) < 1e-15 && errors.worstDeviation_m < 1e-13, ...
    'constant error misread');
errors = stage.analysis.imagingError(struct('error_m', 2e-9 * sin(2 * pi * 500 * time)), ...
    parameters);
assert(errors.worstAverage_m < 1e-14, 'sine leaked into the moving average: %.2e', ...
    errors.worstAverage_m);
assert(abs(errors.worstDeviation_m - 2e-9 / sqrt(2)) < 1e-14, 'sine deviation %.4g', ...
    errors.worstDeviation_m);
end
