function testImagingErrorOnKnownSignals()
% A constant error is all moving average. A sine with whole periods inside the slit time is all moving
% standard deviation, at its amplitude over the square root of two.
p = stage.defaultParameters();
t = stage.model.setpointTimes(p);
time = (0:1 / p.control.rate_Hz:t.finish).';
e = stage.analysis.imagingError(struct('error_m', 3e-9 * ones(size(time))), p);
assert(abs(e.worstAverage_m - 3e-9) < 1e-15 && e.worstDeviation_m < 1e-13, 'constant error misread');
e = stage.analysis.imagingError(struct('error_m', 2e-9 * sin(2 * pi * 500 * time)), p);
assert(e.worstAverage_m < 1e-14, 'sine leaked into the moving average: %.2e', e.worstAverage_m);
assert(abs(e.worstDeviation_m - 2e-9 / sqrt(2)) < 1e-14, 'sine deviation %.4g', e.worstDeviation_m);
end
