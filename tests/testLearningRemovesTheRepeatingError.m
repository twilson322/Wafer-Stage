function testLearningRemovesTheRepeatingError()
%TESTLEARNINGREMOVESTHEREPEATINGERROR The six loops are stable together, and ten learned scans bring the
%   scan-direction average below 1 nm from more than 50 nm. A chuck without the unknown offsets matches the
%   feedforward and needs no learning.
p = stage.defaultParameters();
model = stage.chuck.build(p);
assert(stage.chuck.loopEigenvalue(model.sys, model.sections, model.geometry, p) < 1, 'the loops are unstable');
trials = stage.chuck.learn(p, model, 10);
assert(trials(1).average_m(1) > 50e-9 && trials(end).average_m(1) < 1e-9, 'averages went from %.1f to %.2f nm', 1e9 * trials(1).average_m(1), 1e9 * trials(end).average_m(1));
known = p;
known.six.massError = 0;
known.six.centerOffset_m = [0, 0, 0];
run = stage.chuck.simulateScan(known, model, struct('learned', [], 'noise', false, 'seed', 1));
e = stage.chuck.imagingError(run, model);
assert(max(e.average_m) < 1e-9, 'the exact chuck still errs by %.1f nm', 1e9 * max(e.average_m));
end
