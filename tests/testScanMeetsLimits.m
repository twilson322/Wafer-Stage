function testScanMeetsLimits()
% With both feedforward terms the scan stays inside the imaging limits and neither amplifier saturates.
% Without the snap term it does not.
p = stage.defaultParameters();
out = stage.sim.simulateScan(p, stage.sim.scanOptions(1, 1));
e = stage.analysis.imagingError(out, p);
assert(e.inLimits, 'MA %.2f nm, MSD %.2f nm', 1e9 * e.worstAverage_m, 1e9 * e.worstDeviation_m);
assert(~out.saturated, 'an amplifier reached its voltage limit');
e = stage.analysis.imagingError(stage.sim.simulateScan(p, stage.sim.scanOptions(1, 0)), p);
assert(~e.inLimits, 'the scan met its limits without snap feedforward');
end
