function r = scanStudy(p)
%SCANSTUDY The same scan with feedback alone, with mass feedforward, and with mass and snap feedforward,
%   the same scan with the first design's slower carrier loop, and the settling each one needs.
cases = [0, 0; 1, 0; 1, 1];
r.names = {'feedback', 'mass', 'snap'};
long = p;
long.scan.settle_s = p.study.settleTimes_s(end);
for k = 1:3
    options = stage.sim.scanOptions(cases(k, 1), cases(k, 2));
    r.(r.names{k}) = summary(p, options);
    r.(r.names{k}).settle = settling(long, options);
end
first = p;
first.control.carrierCrossover_Hz = p.study.firstCarrierCrossover_Hz;
r.slowCarrier = summary(first, stage.sim.scanOptions(1, 1));
times = stage.model.setpointTimes(p);
r.times = times;
r.fieldTime_s = 2 * times.accelerate + p.scan.settle_s + times.expose;
time = (0:0.0001:times.finish).';
r.setpoint = stage.model.setpoint(time, p);
r.setpoint.time_s = time;
end

function s = summary(p, options)
out = stage.sim.simulateScan(p, options);
s = stage.analysis.imagingError(out, p);
s.time_s = out.time_s;
s.error_m = out.error_m;
s.offsetPeak_m = max(abs(out.offset_m));
s.peakVoltage_V = out.peakVoltage_V;
s.saturated = out.saturated;
s.peakCurrent_A = max(abs(out.current_A));
end

function s = settling(p, options)
out = stage.sim.simulateScan(p, options);
s.settle_s = p.study.settleTimes_s;
s.average_m = zeros(size(s.settle_s));
s.deviation_m = zeros(size(s.settle_s));
for k = 1:numel(s.settle_s)
    e = stage.analysis.imagingError(out, p, s.settle_s(k));
    s.average_m(k) = e.worstAverage_m;
    s.deviation_m(k) = e.worstDeviation_m;
end
outside = find(s.average_m > p.limit.movingAverage_m | s.deviation_m > p.limit.movingDeviation_m, 1, 'last');
if isempty(outside)
    s.needed_s = 0;
elseif outside == numel(s.settle_s)
    s.needed_s = inf;
else
    s.needed_s = s.settle_s(outside + 1);
end
end
