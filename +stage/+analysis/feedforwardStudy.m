function result = feedforwardStudy(parameters)
%FEEDFORWARDSTUDY Scan error against the snap feedforward's size, as a multiple of the designed
%   value, and against the length of the setpoint's snap ramps in periods of the chuck's
%   mode. Noise is off so that both sweeps show the setpoint's effect alone.
options = stage.sim.scanOptions(1, 1);
options.noise = false;
result.factor = parameters.study.snapGainFactors;
result.factorAverage_m = zeros(size(result.factor));
result.factorDeviation_m = zeros(size(result.factor));
for factorIndex = 1:numel(result.factor)
    options.snapFactor = result.factor(factorIndex);
    errors = stage.analysis.imagingError(stage.sim.simulateScan(parameters, options), parameters);
    result.factorAverage_m(factorIndex) = errors.worstAverage_m;
    result.factorDeviation_m(factorIndex) = errors.worstDeviation_m;
end
design = stage.control.controllerDesign(parameters);
% The first design left the actuator path out of the snap term.
options.snapFactor = 1 / (1 - design.pathSnapShare);
errors = stage.analysis.imagingError(stage.sim.simulateScan(parameters, options), parameters);
result.complianceOnlyAverage_m = errors.worstAverage_m;
result.complianceOnlyDeviation_m = errors.worstDeviation_m;
options.snapFactor = 1;
result.rampPeriods = parameters.study.rampPeriods;
result.rampDeviation_m = zeros(size(result.rampPeriods));
result.rampAverage_m = zeros(size(result.rampPeriods));
for rampPeriodIndex = 1:numel(result.rampPeriods)
    trial = parameters;
    trial.scan.snap_mps4 = parameters.scan.jerk_mps3 / ...
        (result.rampPeriods(rampPeriodIndex) / parameters.chuck.modeFrequency_Hz);
    errors = stage.analysis.imagingError(stage.sim.simulateScan(trial, options), trial);
    result.rampDeviation_m(rampPeriodIndex) = errors.worstDeviation_m;
    result.rampAverage_m(rampPeriodIndex) = errors.worstAverage_m;
end
result.snapFeedforward_kgs2 = design.snapFeedforward;
result.pathSnapShare = design.pathSnapShare;
result.defaultRampPeriods = parameters.scan.jerk_mps3 / parameters.scan.snap_mps4 * ...
    parameters.chuck.modeFrequency_Hz;
result.firstRampPeriods = parameters.scan.jerk_mps3 / parameters.study.firstSnap_mps4 * ...
    parameters.chuck.modeFrequency_Hz;
trial = parameters;
trial.scan.snap_mps4 = parameters.study.firstSnap_mps4;
errors = stage.analysis.imagingError(stage.sim.simulateScan(trial, options), trial);
result.firstRampDeviation_m = errors.worstDeviation_m;
end
