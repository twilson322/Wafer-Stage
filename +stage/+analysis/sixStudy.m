function study = sixStudy(parameters)
%SIXSTUDY The chuck in all six directions: its bending modes, the loops' sensitivity, one scan with
%   feedforward alone, and parameters.learning.trials scans that learn from each other.
model = stage.chuck.build(parameters);
study.parameters = parameters;
study.modes_Hz = model.plate.frequency_radps' / (2 * pi);
study.modeShape = model.plate.nodeShape(:, :, 1:3);
study.loopEigenvalue = stage.chuck.loopEigenvalue(model.sys, model.sections, model.geometry, ...
    parameters);
study.frequency_Hz = logspace(0.5, 3.68, 700);
study.sensitivity = stage.chuck.sensitivity(model, parameters, study.frequency_Hz);
study.trials = stage.chuck.learn(parameters, model, parameters.learning.trials);
study.time_s = model.time_s;
study.exposeStart_s = model.times.exposeStart;
study.exposeEnd_s = model.times.exposeEnd;
quiet = stage.chuck.simulateScan(parameters, model, ...
    struct('learned', [], 'noise', false, 'seed', 1));
study.withoutNoise = stage.chuck.imagingError(quiet, model);
% The same scan with one unknown at a time, and with none.
sources = {'centerOffset', 'massError', 'exact'};
for caseIndex = 1:3
    variant = parameters;
    if caseIndex ~= 2
        variant.six.massError = 0;
    end
    if caseIndex ~= 1
        variant.six.centerOffset_m = [0, 0, 0];
    end
    run = stage.chuck.simulateScan(variant, model, ...
        struct('learned', [], 'noise', false, 'seed', 1));
    study.(sources{caseIndex}) = stage.chuck.imagingError(run, model);
end
end
