function study = lotStudy(parameters)
%LOTSTUDY A lot of wafers on a chuck that warms up. After every field the heat of the exposure and
%   of the coils is added, and the chuck's expansion moves the field on the wafer away from where
%   the sensors interpolate the corners say it is. That overlay error is computed four ways: with no
%   correction, with an alignment of every wafer when it is loaded that removes shift, rotation and
%   scale, with an alignment that also removes bends up to third order, and with a thermal model
%   that predicts the drift during the wafer too. The thermal model knows the heat only within
%   parameters.lot.modelHeatError. Sensors drift as a random walk.
heatModel = stage.heat.chuckModel(parameters);
lot = parameters.lot;
geometry = stage.chuck.geometry(parameters, stage.chuck.plateModes(parameters));
fields = fieldCenters(parameters);
count = size(fields, 1);
times = stage.model.setpointTimes(parameters);
fieldTime = 2 * times.accelerate + parameters.scan.settle_s + times.expose + lot.stepTime_s;

% Average heat while exposing: absorbed light, and the horizontal coils' losses while accelerating.
force = parameters.chuck.mass_kg * parameters.scan.acceleration_mps2 / 2;
resistive = parameters.lorentz.resistance_ohm * (force / parameters.lorentz.forceConstant_NpA)^2;
coil = resistive * 2 * times.accelerate / fieldTime * parameters.heat.coilLeakShare;
atCoils = heatModel.interpolate(geometry.horizontal(1:2, :))' * [coil; coil];
atField = heatModel.interpolate(fields)' * parameters.heat.exposure_W * times.expose / fieldTime;
stepper = @(step_s) (heatModel.capacity / step_s + heatModel.conduction);
[Lf, Uf] = lu(full(stepper(fieldTime)));
[Ll, Ul] = lu(full(stepper(lot.loadTime_s)));

% In-plane displacement read interpolate the sensors, and interpolate each field.
sensorRows = zeros(4, 2 * numel(heatModel.X));
interpolate = heatModel.interpolate(geometry.sensor);
sensorRows([1, 3], 1:2:end) = interpolate([1, 3], :);
sensorRows([2, 4], 2:2:end) = interpolate([2, 4], :);
sensorArm = [1, 0, -geometry.sensor(1, 2);
    0, 1, geometry.sensor(2, 1);
    1, 0, -geometry.sensor(3, 2);
    0, 1, geometry.sensor(4, 1)];
fieldAt = heatModel.interpolate(fields);
toField = zeros(2 * count, 2 * numel(heatModel.X));
toField(1:count, 1:2:end) = fieldAt;
toField(count + 1:end, 2:2:end) = fieldAt;
rigidAtField = [ones(count, 1), zeros(count, 1), -fields(:, 2);
    zeros(count, 1), ones(count, 1), fields(:, 1)];
% The controller holds the sensors' readings, so the chuck's own rigid shift is what they misread.
overlayMap = (toField - rigidAtField * (pinv(sensorArm) * sensorRows)) * heatModel.expand;
driftMap = -rigidAtField * pinv(sensorArm);
linear = [ones(count, 1), fields, zeros(count, 3); zeros(count, 3), ones(count, 1), fields];
x = fields(:, 1) / lot.waferRadius_m;
y = fields(:, 2) / lot.waferRadius_m;
terms = [ones(count, 1), x, y, x.^2, x .* y, y.^2, x.^3, x.^2 .* y, x .* y.^2, y.^3];
fits = {linear * pinv(linear), kron(eye(2), terms * pinv(terms))};

randn('state', parameters.sim.seed); %#ok<RAND>
warm = zeros(numel(heatModel.X), 1);
modeled = warm;
drift = zeros(4, 1);
study.parameters = parameters;
study.fields = fields;
study.error_m = zeros(2 * count, lot.wafers, 4);
study.driftOnly_m = zeros(2 * count, lot.wafers);
study.temperature_K = zeros(count * lot.wafers, 1);
study.time_s = zeros(count * lot.wafers, 1);
clock_ = 0;
for wafer = 1:lot.wafers
    % Alignment measures marks interpolate every field when the wafer is loaded and removes shift,
    % rotation and scale.
    start = overlayMap * warm + driftMap * drift + lot.markNoise_m * randn(2 * count, 1);
    aligned = fits{1} * start;
    alignedHigher = fits{2} * start;
    modeledStart = overlayMap * modeled;
    driftStart = driftMap * drift;
    for n = 1:count
        heat = atCoils + atField(:, n);
        warm = Uf \ (Lf \ (heatModel.capacity * warm / fieldTime + heat));
        modeled = Uf \ (Lf \ ...
            (heatModel.capacity * modeled / fieldTime + heat * (1 + lot.modelHeatError)));
        drift = drift + lot.sensorDrift_mprtHour * sqrt(fieldTime / 3600) * randn(4, 1);
        clock_ = clock_ + fieldTime;
        own = [n, count + n];
        raw = overlayMap(own, :) * warm + driftMap(own, :) * drift;
        predicted = overlayMap(own, :) * modeled - modeledStart(own);
        study.error_m(own, wafer, 1) = raw;
        study.error_m(own, wafer, 2) = raw - aligned(own);
        study.error_m(own, wafer, 3) = raw - alignedHigher(own);
        study.error_m(own, wafer, 4) = raw - alignedHigher(own) - predicted;
        study.driftOnly_m(own, wafer) = driftMap(own, :) * drift - driftStart(own);
        entry = (wafer - 1) * count + n;
        study.temperature_K(entry) = mean(warm);
        study.time_s(entry) = clock_;
    end
    if wafer == 1 || wafer == lot.wafers
        study.map{1 + (wafer > 1)} = reshape(warm, size(heatModel.X));
    end
    warm = Ul \ (Ll \ (heatModel.capacity * warm / lot.loadTime_s));
    modeled = Ul \ (Ll \ (heatModel.capacity * modeled / lot.loadTime_s));
    drift = drift + lot.sensorDrift_mprtHour * sqrt(lot.loadTime_s / 3600) * randn(4, 1);
    clock_ = clock_ + lot.loadTime_s;
end
study.fieldTime_s = fieldTime;
study.waferTime_s = count * fieldTime + lot.loadTime_s;
study.coilHeat_W = 2 * coil;
study.exposureHeat_W = parameters.heat.exposure_W * times.expose / fieldTime;
study.waferSpread_m = squeeze(3 * sqrt(mean(study.error_m.^2, 1)));
study.lotSpread_m = 3 * sqrt(squeeze(mean(mean(study.error_m.^2, 1), 2)));
study.driftSpread_m = 3 * sqrt(mean(study.driftOnly_m(:).^2));
end

function fields = fieldCenters(parameters)
lot = parameters.lot;
[column, row] = ndgrid(1:lot.fieldsAcross, 1:lot.fieldsAlong);
x = (row(:) - (lot.fieldsAlong + 1) / 2) * parameters.scan.fieldLength_m;
y = (column(:) - (lot.fieldsAcross + 1) / 2) * lot.fieldWidth_m;
fields = [x, y];
corner = hypot(abs(x) + parameters.scan.fieldLength_m / 2, abs(y) + lot.fieldWidth_m / 2);
fields = fields(corner <= lot.waferRadius_m + 1e-9, :);
end
