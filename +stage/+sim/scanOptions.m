function options = scanOptions(massFactor, snapFactor)
%SCANOPTIONS Options for simulateScan with both feedforward terms scaled as given, the coupling
%   cancelled as designed, sensor noise on and no injection.
options = struct('massFactor', massFactor, 'snapFactor', snapFactor, 'couplingFactor', 1, ...
    'noise', true, 'injection', []);
end
