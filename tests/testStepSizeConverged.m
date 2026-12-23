function testStepSizeConverged()
% Halving the integration step changes the scan error by less than a hundredth of a nanometer.
parameters = stage.defaultParameters();
options = stage.sim.scanOptions(1, 1);
coarse = stage.sim.simulateScan(parameters, options);
parameters.sim.step_s = parameters.sim.step_s / 2;
fine = stage.sim.simulateScan(parameters, options);
difference = max(abs(coarse.error_m - fine.error_m));
assert(difference < 1e-11, 'error changed by %.2e m', difference);
end
