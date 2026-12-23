function S = sensitivity(model, p, frequency_Hz)
%SENSITIVITY Magnitude of each direction's sensitivity with all six loops closed, one row per direction.
[V, L] = eig(model.sys.A);
left = model.geometry.toMotion * model.sys.C * V;
right = V \ (model.sys.B * model.geometry.allocation);
S = zeros(6, numel(frequency_Hz));
for k = 1:numel(frequency_Hz)
    z = exp(2i * pi * frequency_Hz(k) * model.sys.period);
    controller = zeros(6);
    for d = 1:6
        controller(d, d) = stage.control.sectionsResponse(model.sections{d}, z) * z^(-p.control.delaySamples);
    end
    S(:, k) = abs(diag(inv(eye(6) + left * (right ./ (z - diag(L))) * controller)));
end
end
