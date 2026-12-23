function result = imagingError(out, parameters, settle_s)
%IMAGINGERROR Moving average (MA) and moving standard deviation (MSD) of the servo error for each
%   point of the field, over the samples in which the slit covers that point. MA shifts the printed
%   image and MSD blurs it. result.point_m is the point's place in the field. settle_s,
%   scan.settle_s by default, starts the exposure earlier than the simulated scan planned.
if nargin < 3
    settle_s = parameters.scan.settle_s;
end
time = stage.model.setpointTimes(parameters);
T = 1 / parameters.control.rate_Hz;
window = round(time.slit / T);
first = round((time.accelerate + settle_s) / T) + 1;
last = first + round(time.expose / T);
count = last - first - window + 1;
sums = [0; cumsum(out.error_m(first:last))];
squares = [0; cumsum(out.error_m(first:last).^2)];
start = (1:count).';
average = (sums(start + window) - sums(start)) / window;
power = (squares(start + window) - squares(start)) / window;
result.point_m = (start - 1) * T * parameters.scan.velocity_mps;
result.movingAverage_m = average;
result.movingDeviation_m = sqrt(max(power - average.^2, 0));
result.worstAverage_m = max(abs(average));
result.worstDeviation_m = max(result.movingDeviation_m);
result.inLimits = result.worstAverage_m <= parameters.limit.movingAverage_m && ...
    result.worstDeviation_m <= parameters.limit.movingDeviation_m;
end
