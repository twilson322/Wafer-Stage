function runStudy(name)
%RUNSTUDY Run one study ('loop', 'scan', 'feedforward', 'six' or 'lot') with the default parameters and save its result to
%   results/<name>.mat.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
p = stage.defaultParameters();
stage.validateParameters(p);
switch name
    case 'loop'
        result = stage.analysis.loopStudy(p);
    case 'scan'
        result = stage.analysis.scanStudy(p);
    case 'feedforward'
        result = stage.analysis.feedforwardStudy(p);
    case 'six'
        result = stage.analysis.sixStudy(p);
    case 'lot'
        result = stage.analysis.lotStudy(p);
    otherwise
        error('stage:unknownStudy', 'unknown study "%s"', name);
end
results = fullfile(root, 'results');
if ~exist(results, 'dir')
    mkdir(results);
end
save('-v7', fullfile(results, [name, '.mat']), 'result', 'p');
fprintf('saved results/%s.mat\n', name);
end
