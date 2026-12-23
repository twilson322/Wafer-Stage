function r = feedforwardStudy(p)
%FEEDFORWARDSTUDY Scan error against the snap feedforward's size, as a multiple of the designed
%   value, and against the length of the setpoint's snap ramps in periods of the chuck's
%   mode. Noise is off so that both sweeps show the setpoint's effect alone.
options = stage.sim.scanOptions(1, 1);
options.noise = false;
r.factor = p.study.snapGainFactors;
r.factorAverage_m = zeros(size(r.factor));
r.factorDeviation_m = zeros(size(r.factor));
for k = 1:numel(r.factor)
    options.snapFactor = r.factor(k);
    e = stage.analysis.imagingError(stage.sim.simulateScan(p, options), p);
    r.factorAverage_m(k) = e.worstAverage_m;
    r.factorDeviation_m(k) = e.worstDeviation_m;
end
design = stage.control.controllerDesign(p);
% The first design left the actuator path out of the snap term.
options.snapFactor = 1 / (1 - design.pathSnapShare);
e = stage.analysis.imagingError(stage.sim.simulateScan(p, options), p);
r.complianceOnlyAverage_m = e.worstAverage_m;
r.complianceOnlyDeviation_m = e.worstDeviation_m;
options.snapFactor = 1;
r.rampPeriods = p.study.rampPeriods;
r.rampDeviation_m = zeros(size(r.rampPeriods));
r.rampAverage_m = zeros(size(r.rampPeriods));
for k = 1:numel(r.rampPeriods)
    trial = p;
    trial.scan.snap_mps4 = p.scan.jerk_mps3 / (r.rampPeriods(k) / p.chuck.modeFrequency_Hz);
    e = stage.analysis.imagingError(stage.sim.simulateScan(trial, options), trial);
    r.rampDeviation_m(k) = e.worstDeviation_m;
    r.rampAverage_m(k) = e.worstAverage_m;
end
r.snapFeedforward_kgs2 = design.snapFeedforward;
r.pathSnapShare = design.pathSnapShare;
r.defaultRampPeriods = p.scan.jerk_mps3 / p.scan.snap_mps4 * p.chuck.modeFrequency_Hz;
r.firstRampPeriods = p.scan.jerk_mps3 / p.study.firstSnap_mps4 * p.chuck.modeFrequency_Hz;
trial = p;
trial.scan.snap_mps4 = p.study.firstSnap_mps4;
e = stage.analysis.imagingError(stage.sim.simulateScan(trial, options), trial);
r.firstRampDeviation_m = e.worstDeviation_m;
end
