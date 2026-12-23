function S = sensitivity(model, parameters, frequency_Hz)
%SENSITIVITY Magnitude of each direction's sensitivity with all six loops closed, one row per
%direction.
[V, L] = eig(model.sys.A);
left = model.geometry.toMotion * model.sys.C * V;
right = V \ (model.sys.B * model.geometry.allocation);
S = zeros(6, numel(frequency_Hz));
for frequencyIndex = 1:numel(frequency_Hz)
    z = exp(2i * pi * frequency_Hz(frequencyIndex) * model.sys.period);
    controller = zeros(6);
    for axisIndex = 1:6
        controller(axisIndex, ...
            axisIndex) = stage.control.sectionsResponse(model.sections{axisIndex}, z) * ...
            z^(-parameters.control.delaySamples);
    end
    S(:, frequencyIndex) = abs(diag(inv(eye(6) + left * (right ./ (z - diag(L))) * controller)));
end
end
