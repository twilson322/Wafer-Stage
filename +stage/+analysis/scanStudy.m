function result = scanStudy(parameters)
%SCANSTUDY The same scan with feedback alone, with mass feedforward, and with mass and snap
%   feedforward, the same scan with the first design's slower carrier loop, and the settling each
%   one needs.
cases = [0, 0; 1, 0; 1, 1];
result.names = {'feedback', 'mass', 'snap'};
long = parameters;
long.scan.settle_s = parameters.study.settleTimes_s(end);
for caseIndex = 1:3
    options = stage.sim.scanOptions(cases(caseIndex, 1), cases(caseIndex, 2));
    result.(result.names{caseIndex}) = summary(parameters, options);
    result.(result.names{caseIndex}).settle = settling(long, options);
end
first = parameters;
first.control.carrierCrossover_Hz = parameters.study.firstCarrierCrossover_Hz;
result.slowCarrier = summary(first, stage.sim.scanOptions(1, 1));
times = stage.model.setpointTimes(parameters);
result.times = times;
result.fieldTime_s = 2 * times.accelerate + parameters.scan.settle_s + times.expose;
time = (0:0.0001:times.finish).';
result.setpoint = stage.model.setpoint(time, parameters);
result.setpoint.time_s = time;
end

function report = summary(parameters, options)
out = stage.sim.simulateScan(parameters, options);
report = stage.analysis.imagingError(out, parameters);
report.time_s = out.time_s;
report.error_m = out.error_m;
report.offsetPeak_m = max(abs(out.offset_m));
report.peakVoltage_V = out.peakVoltage_V;
report.saturated = out.saturated;
report.peakCurrent_A = max(abs(out.current_A));
end

function report = settling(parameters, options)
out = stage.sim.simulateScan(parameters, options);
report.settle_s = parameters.study.settleTimes_s;
report.average_m = zeros(size(report.settle_s));
report.deviation_m = zeros(size(report.settle_s));
for settleIndex = 1:numel(report.settle_s)
    errors = stage.analysis.imagingError(out, parameters, report.settle_s(settleIndex));
    report.average_m(settleIndex) = errors.worstAverage_m;
    report.deviation_m(settleIndex) = errors.worstDeviation_m;
end
outside = find(report.average_m > parameters.limit.movingAverage_m | ...
    report.deviation_m > parameters.limit.movingDeviation_m, 1, 'last');
if isempty(outside)
    report.needed_s = 0;
elseif outside == numel(report.settle_s)
    report.needed_s = inf;
else
    report.needed_s = report.settle_s(outside + 1);
end
end
