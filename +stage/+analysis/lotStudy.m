function study = lotStudy(p)
%LOTSTUDY A lot of wafers on a chuck that warms up. After every field the heat of the exposure and of the
%   coils is added, and the chuck's expansion moves the field on the wafer away from where the sensors at
%   the corners say it is. That overlay error is computed four ways: with no correction, with an alignment
%   of every wafer when it is loaded that removes shift, rotation and scale, with an alignment that also
%   removes bends up to third order, and with a thermal model that predicts the drift during the wafer too.
%   The thermal model knows the heat only within p.lot.modelHeatError. Sensors drift as a random walk.
m = stage.heat.chuckModel(p);
l = p.lot;
g = stage.chuck.geometry(p, stage.chuck.plateModes(p));
fields = fieldCenters(p);
count = size(fields, 1);
times = stage.model.setpointTimes(p);
fieldTime = 2 * times.accelerate + p.scan.settle_s + times.expose + l.stepTime_s;

% Average heat while exposing: absorbed light, and the horizontal coils' losses while accelerating.
force = p.chuck.mass_kg * p.scan.acceleration_mps2 / 2;
resistive = p.lorentz.resistance_ohm * (force / p.lorentz.forceConstant_NpA)^2;
coil = resistive * 2 * times.accelerate / fieldTime * p.heat.coilLeakShare;
atCoils = m.interpolate(g.horizontal(1:2, :))' * [coil; coil];
atField = m.interpolate(fields)' * p.heat.exposure_W * times.expose / fieldTime;
stepper = @(dt) (m.capacity / dt + m.conduction);
[Lf, Uf] = lu(full(stepper(fieldTime)));
[Ll, Ul] = lu(full(stepper(l.loadTime_s)));

% In-plane displacement read at the sensors, and at each field.
sensorRows = zeros(4, 2 * numel(m.X));
at = m.interpolate(g.sensor);
sensorRows([1, 3], 1:2:end) = at([1, 3], :);
sensorRows([2, 4], 2:2:end) = at([2, 4], :);
sensorArm = [1, 0, -g.sensor(1, 2); 0, 1, g.sensor(2, 1); 1, 0, -g.sensor(3, 2); 0, 1, g.sensor(4, 1)];
fieldAt = m.interpolate(fields);
toField = zeros(2 * count, 2 * numel(m.X));
toField(1:count, 1:2:end) = fieldAt;
toField(count + 1:end, 2:2:end) = fieldAt;
rigidAtField = [ones(count, 1), zeros(count, 1), -fields(:, 2); zeros(count, 1), ones(count, 1), fields(:, 1)];
% The controller holds the sensors' readings, so the chuck's own rigid shift is what they misread.
overlayMap = (toField - rigidAtField * (pinv(sensorArm) * sensorRows)) * m.expand;
driftMap = -rigidAtField * pinv(sensorArm);
linear = [ones(count, 1), fields, zeros(count, 3); zeros(count, 3), ones(count, 1), fields];
x = fields(:, 1) / l.waferRadius_m;
y = fields(:, 2) / l.waferRadius_m;
terms = [ones(count, 1), x, y, x.^2, x .* y, y.^2, x.^3, x.^2 .* y, x .* y.^2, y.^3];
fits = {linear * pinv(linear), kron(eye(2), terms * pinv(terms))};

randn('state', p.sim.seed); %#ok<RAND>
warm = zeros(numel(m.X), 1);
modeled = warm;
drift = zeros(4, 1);
study.parameters = p;
study.fields = fields;
study.error_m = zeros(2 * count, l.wafers, 4);
study.driftOnly_m = zeros(2 * count, l.wafers);
study.temperature_K = zeros(count * l.wafers, 1);
study.time_s = zeros(count * l.wafers, 1);
clock_ = 0;
for wafer = 1:l.wafers
    % Alignment measures marks at every field when the wafer is loaded and removes shift, rotation and scale.
    start = overlayMap * warm + driftMap * drift + l.markNoise_m * randn(2 * count, 1);
    aligned = fits{1} * start;
    alignedHigher = fits{2} * start;
    modeledStart = overlayMap * modeled;
    driftStart = driftMap * drift;
    for n = 1:count
        heat = atCoils + atField(:, n);
        warm = Uf \ (Lf \ (m.capacity * warm / fieldTime + heat));
        modeled = Uf \ (Lf \ (m.capacity * modeled / fieldTime + heat * (1 + l.modelHeatError)));
        drift = drift + l.sensorDrift_mprtHour * sqrt(fieldTime / 3600) * randn(4, 1);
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
    if wafer == 1 || wafer == l.wafers
        study.map{1 + (wafer > 1)} = reshape(warm, size(m.X));
    end
    warm = Ul \ (Ll \ (m.capacity * warm / l.loadTime_s));
    modeled = Ul \ (Ll \ (m.capacity * modeled / l.loadTime_s));
    drift = drift + l.sensorDrift_mprtHour * sqrt(l.loadTime_s / 3600) * randn(4, 1);
    clock_ = clock_ + l.loadTime_s;
end
study.fieldTime_s = fieldTime;
study.waferTime_s = count * fieldTime + l.loadTime_s;
study.coilHeat_W = 2 * coil;
study.exposureHeat_W = p.heat.exposure_W * times.expose / fieldTime;
study.waferSpread_m = squeeze(3 * sqrt(mean(study.error_m.^2, 1)));
study.lotSpread_m = 3 * sqrt(squeeze(mean(mean(study.error_m.^2, 1), 2)));
study.driftSpread_m = 3 * sqrt(mean(study.driftOnly_m(:).^2));
end

function fields = fieldCenters(p)
l = p.lot;
[column, row] = ndgrid(1:l.fieldsAcross, 1:l.fieldsAlong);
x = (row(:) - (l.fieldsAlong + 1) / 2) * p.scan.fieldLength_m;
y = (column(:) - (l.fieldsAcross + 1) / 2) * l.fieldWidth_m;
fields = [x, y];
corner = hypot(abs(x) + p.scan.fieldLength_m / 2, abs(y) + l.fieldWidth_m / 2);
fields = fields(corner <= l.waferRadius_m + 1e-9, :);
end
