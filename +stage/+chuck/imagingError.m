function blur = imagingError(out, model)
%IMAGINGERROR Worst moving average and moving standard deviation, over the slit's passage, of the
%   error of the point under the lens during the exposure, for x, y and z.
period = model.sys.period;
window = round(model.times.slit / period);
exposed = find(model.time_s >= model.times.exposeStart & model.time_s <= model.times.exposeEnd);
errors = out.error_m(:, exposed)';
total = cumsum([zeros(1, 3); errors]);
squares = cumsum([zeros(1, 3); errors.^2]);
average = (total(window + 1:end, :) - total(1:end - window, :)) / window;
deviation = sqrt(max((squares(window + 1:end, :) - squares(1:end - window, :)) / window - ...
    average.^2, 0));
blur.average_m = max(abs(average));
blur.deviation_m = max(deviation);
end
