function testScanMeetsLimits()
% With both feedforward terms the scan stays inside the imaging limits and neither amplifier
% saturates. Without the snap term it does not.
parameters = stage.defaultParameters();
out = stage.sim.simulateScan(parameters, stage.sim.scanOptions(1, 1));
errors = stage.analysis.imagingError(out, parameters);
assert(errors.inLimits, 'MA %.2f nm, MSD %.2f nm', 1e9 * errors.worstAverage_m, ...
    1e9 * errors.worstDeviation_m);
assert(~out.saturated, 'an amplifier reached its voltage limit');
errors = stage.analysis.imagingError(stage.sim.simulateScan(parameters, ...
    stage.sim.scanOptions(1, 0)), parameters);
assert(~errors.inLimits, 'the scan met its limits without snap feedforward');
end
