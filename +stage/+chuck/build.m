function model = build(parameters)
%BUILD Everything a six-direction scan needs: the plate's modes, the geometry, the sampled plant,
%   the controllers, the setpoint and the carrier's following error from Part 1's scan-axis
%   simulation.
model.plate = stage.chuck.plateModes(parameters);
model.geometry = stage.chuck.geometry(parameters, model.plate);
model.sys = stage.chuck.plant(parameters, model.plate, model.geometry);
[model.sections, gains] = stage.chuck.controllers(parameters, model.plate, model.geometry);
scan = stage.sim.simulateScan(parameters, stage.sim.scanOptions(1, 1));
model.time_s = scan.time_s;
model.samples = numel(scan.time_s);
model.setpoint = stage.model.setpoint(model.time_s, parameters);
middle = stage.model.setpoint(model.time_s + model.sys.period / 2, parameters);
model.middleAcceleration = middle.acceleration;
model.ahead = stage.model.setpoint(model.time_s + gains.lead_s, parameters);
model.times = stage.model.setpointTimes(parameters);
halfway = stage.model.setpoint((model.times.exposeStart + model.times.exposeEnd) / 2, parameters);
model.middle = halfway.position;
% The carrier lags the chuck by a few micrometers along the scan and is taken to be still otherwise.
model.carrier = [-scan.offset_m'; zeros(5, model.samples)];
% A force on the chuck, held over one sample. It enters like the stray stiffness's force.
stray = [parameters.six.strayStiffness_Npm, parameters.six.strayStiffness_Nmprad];
model.disturb = model.sys.G ./ stray;
end
