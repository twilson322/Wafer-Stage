# Dual-Stage Maglev Wafer Stage at Nanometer Precision

A lithography wafer stage, from one scan axis to a chuck in six directions that warms up: an {carrierKg} kg carrier, a {chuckKg} kg levitated chuck with a {modeHz} Hz flexible mode, and a fourth-order setpoint at {accelerationG} g. The scan holds a worst moving average of {worstAverageNm} nm and a worst moving standard deviation of {worstDeviationNm} nm.

The project is built in three parts:

1. **One scan axis** (done): both stages, both amplifiers, one flexible mode, sampled controllers with delay, and mass and snap feedforward.
2. **Six directions** (done): a plate chuck with eight actuators and eight sensors, the error at the point under the lens, floor vibration, and iterative learning.
3. **Heat over a lot** (done): a finite-element chuck that warms up, sensor drift, wafer alignment, and an error budget.

Project page: {siteUrl}

## Parts 2 and 3 Results

- With a {massErrorPercent}% mass error and an offset center of mass, the first scan errs by {sixFirstNm} nm on average. Learning brings it under {averageLimitNm} nm from scan {sixScans} on.
- Over {lotWafers} wafers the chuck warms by {lotWarmMk} mK. The overlay error on the last wafer is {rawLastNm} nm uncorrected, {linearLastNm} nm after a linear alignment and {cubicLastNm} nm after a third-order one (three standard deviations).
- Motion and heat together: {budgetNm} nm against a limit of {overlayLimitNm} nm.

## Part 1 Results

- Snap feedforward cut the worst moving average from {massAverageNm} to {worstAverageNm} nm and the deviation from {massDeviationNm} to {worstDeviationNm} nm over mass feedforward alone.
- Setpoint ramps of {rampPeriods} mode periods leave {rampNm} nm of deviation, against {firstRampNm} nm at {firstRampPeriods} periods.
- Phase margin {phaseMargin} degrees, gain margin {gainMargin} dB, peak sensitivity {sensitivityDb} dB, from the exactly sampled loop.
- The plant response measured by sine injection matches the analysis within {sinePercent}%.

## Running It

```matlab
cd tests
runAllTests                % {testCount} tests, about {testSeconds} s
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
