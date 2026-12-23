# Dual-Stage Maglev Wafer Stage at Nanometer Precision

A lithography wafer stage, from one scan axis to a chuck in six directions that warms up: an 80 kg carrier, a 20 kg levitated chuck with a 700 Hz flexible mode, and a fourth-order setpoint at 3 g. The scan holds a worst moving average of 0.71 nm and a worst moving standard deviation of 0.74 nm.

The project is built in three parts:

1. **One scan axis** (done): both stages, both amplifiers, one flexible mode, sampled controllers with delay, and mass and snap feedforward.
2. **Six directions** (done): a plate chuck with eight actuators and eight sensors, the error at the point under the lens, floor vibration, and iterative learning.
3. **Heat over a lot** (done): a finite-element chuck that warms up, sensor drift, wafer alignment, and an error budget.

Project page: https://whoistristanwilson.com/wafer-stage/

## Parts 2 and 3 Results

- With a 0.3% mass error and an offset center of mass, the first scan errs by 107 nm on average. Learning brings it under 1 nm from scan 5 on.
- Over 25 wafers the chuck warms by 217 mK. The overlay error on the last wafer is 4.4 nm uncorrected, 1.56 nm after a linear alignment and 0.58 nm after a third-order one (three standard deviations).
- Motion and heat together: 0.65 nm against a limit of 3 nm.

## Part 1 Results

- Snap feedforward cut the worst moving average from 2.3 to 0.71 nm and the deviation from 5.5 to 0.74 nm over mass feedforward alone.
- Setpoint ramps of 2 mode periods leave 0.74 nm of deviation, against 4.4 nm at 1.4 periods.
- Phase margin 44 degrees, gain margin 7.2 dB, peak sensitivity 5.6 dB, from the exactly sampled loop.
- The plant response measured by sine injection matches the analysis within 1.0%.

## Running It

```matlab
cd tests
runAllTests                % 12 tests, about 30 s
cd ..
addpath scripts
runStudy('loop')
runStudy('scan')
runStudy('feedforward')    % a few minutes
runStudy('six')
runStudy('lot')
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `+stage/defaultParameters.m`: every tunable value
- `+stage/+model`: the setpoint, the plant and the chuck's compliance
- `+stage/+control`: the digital controllers and the loop response
- `+stage/+chuck`: the plate, its actuators, sensors and controllers, the six-direction scan and the learning
- `+stage/+heat`: heat conduction and expansion of the chuck
- `+stage/+sim`: the scan simulation
- `+stage/+analysis`: imaging error and the studies
- `tests`: the automated tests
