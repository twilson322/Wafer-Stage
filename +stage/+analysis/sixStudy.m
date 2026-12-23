function study = sixStudy(p)
%SIXSTUDY The chuck in all six directions: its bending modes, the loops' sensitivity, one scan with
%   feedforward alone, and p.learning.trials scans that learn from each other.
model = stage.chuck.build(p);
study.parameters = p;
study.modes_Hz = model.plate.frequency_radps' / (2 * pi);
study.modeShape = model.plate.nodeShape(:, :, 1:3);
study.loopEigenvalue = stage.chuck.loopEigenvalue(model.sys, model.sections, model.geometry, p);
study.frequency_Hz = logspace(0.5, 3.68, 700);
study.sensitivity = stage.chuck.sensitivity(model, p, study.frequency_Hz);
study.trials = stage.chuck.learn(p, model, p.learning.trials);
study.time_s = model.time_s;
study.exposeStart_s = model.times.exposeStart;
study.exposeEnd_s = model.times.exposeEnd;
quiet = stage.chuck.simulateScan(p, model, struct('learned', [], 'noise', false, 'seed', 1));
study.withoutNoise = stage.chuck.imagingError(quiet, model);
% The same scan with one unknown at a time, and with none.
sources = {'centerOffset', 'massError', 'exact'};
for k = 1:3
    q = p;
    if k ~= 2
        q.six.massError = 0;
    end
    if k ~= 1
        q.six.centerOffset_m = [0, 0, 0];
    end
    run = stage.chuck.simulateScan(q, model, struct('learned', [], 'noise', false, 'seed', 1));
    study.(sources{k}) = stage.chuck.imagingError(run, model);
end
end
