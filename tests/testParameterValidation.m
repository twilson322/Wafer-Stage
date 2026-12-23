function testParameterValidation()
% A snap limit too low to reach the scan acceleration is rejected with a message naming the
% parameter.
parameters = stage.defaultParameters();
parameters.scan.snap_mps4 = 2e5;
try
    stage.validateParameters(parameters);
    error('test:noError', 'validation accepted a setpoint that cannot reach its acceleration');
catch caught
    assert(strcmp(caught.identifier, 'stage:invalidParameter'), 'wrong error: %s', caught.message);
    assert(~isempty(strfind(caught.message, 'scan.snap_mps4')), ... %#ok<STREMP>
        'message does not name the parameter');
end
end
