function runStudy(name)
%RUNSTUDY Run one study ('loop', 'scan', 'feedforward', 'six' or 'lot') with the default parameters
%   and save its result to results/<name>.mat.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
parameters = stage.defaultParameters();
stage.validateParameters(parameters);
switch name
    case 'loop'
        result = stage.analysis.loopStudy(parameters);
    case 'scan'
        result = stage.analysis.scanStudy(parameters);
    case 'feedforward'
        result = stage.analysis.feedforwardStudy(parameters);
    case 'six'
        result = stage.analysis.sixStudy(parameters);
    case 'lot'
        result = stage.analysis.lotStudy(parameters);
    otherwise
        error('stage:unknownStudy', 'unknown study "%s"', name);
end
results = fullfile(root, 'results');
if ~exist(results, 'dir')
    mkdir(results);
end
saved = struct('result', {result}, 'p', parameters);
save('-v7', fullfile(results, [name, '.mat']), '-struct', 'saved');
fprintf('saved results/%s.mat\n', name);
end
