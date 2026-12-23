function testSineMeasurement()
% Sines injected into the nonlinear simulation measure the plant response the analysis computes.
parameters = stage.defaultParameters();
for f = [120, 600]
    computed = stage.control.loopResponse(parameters, f);
    measured = stage.analysis.measurePlant(parameters, f);
    assert(abs(measured / abs(computed.plant) - 1) < 0.02, ...
        'at %d Hz measured %.4g, computed %.4g m/A', f, measured, abs(computed.plant));
end
end
