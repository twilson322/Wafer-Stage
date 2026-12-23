function r = imagingError(out, p, settle_s)
%IMAGINGERROR Moving average (MA) and moving standard deviation (MSD) of the servo error for each point of
%   the field, over the samples in which the slit covers that point. MA shifts the printed image and MSD
%   blurs it. r.point_m is the point's place in the field. settle_s, scan.settle_s by default, starts the
%   exposure earlier than the simulated scan planned.
if nargin < 3
    settle_s = p.scan.settle_s;
end
t = stage.model.setpointTimes(p);
T = 1 / p.control.rate_Hz;
window = round(t.slit / T);
first = round((t.accelerate + settle_s) / T) + 1;
last = first + round(t.expose / T);
count = last - first - window + 1;
sums = [0; cumsum(out.error_m(first:last))];
squares = [0; cumsum(out.error_m(first:last).^2)];
start = (1:count).';
average = (sums(start + window) - sums(start)) / window;
power = (squares(start + window) - squares(start)) / window;
r.point_m = (start - 1) * T * p.scan.velocity_mps;
r.movingAverage_m = average;
r.movingDeviation_m = sqrt(max(power - average.^2, 0));
r.worstAverage_m = max(abs(average));
r.worstDeviation_m = max(r.movingDeviation_m);
r.inLimits = r.worstAverage_m <= p.limit.movingAverage_m && r.worstDeviation_m <= p.limit.movingDeviation_m;
end
