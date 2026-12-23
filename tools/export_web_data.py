"""Writes the wafer stage page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""
import sys

import numpy as np

from lot_results import chuck_numbers
from page_export import load, plain, require, rounded, write

NM = 1e9
PRINT_SCALE = 20
PRINT_LINE_NM = 100


def main(site_folder, registry_path):
    loop, p = load("loop")
    scan, _ = load("scan")
    feedforward, _ = load("feedforward")
    mass, snap, slow = scan.mass, scan.snap, scan.slowCarrier
    limit_average, limit_deviation = p.limit.movingAverage_m, p.limit.movingDeviation_m
    factor = np.atleast_1d(feedforward.factor)
    deviation = np.atleast_1d(feedforward.factorDeviation_m)
    average = np.atleast_1d(feedforward.factorAverage_m)

    require(snap.worstAverage_m <= limit_average and snap.worstDeviation_m <= limit_deviation, "the scan misses its limits")
    require(mass.worstAverage_m > limit_average and mass.worstDeviation_m > limit_deviation, "mass feedforward alone now meets a limit; update the text")
    require(np.isinf(mass.settle.needed_s) and snap.settle.needed_s == 0, "the settling comparison changed; update the text")
    require(not snap.saturated, "an amplifier saturates in the default scan")
    require(abs(factor[np.argmin(deviation)] - 1) <= 0.13, "the best snap gain moved away from the calculated value")
    require(0.8 < deviation[-1] / deviation[0] < 1.25 and 0.8 < average[-1] / average[0] < 1.25, "doubling the snap gain is no longer about as bad as none; update the text")
    require(scan.feedback.worstAverage_m > 1e-5, "feedback alone no longer errs by tens of micrometers")

    at_default = float(np.atleast_1d(deviation)[np.argmin(np.abs(factor - 1))])
    numbers = {
        "worstAverageNm": f"{NM * snap.worstAverage_m:.2f}", "worstDeviationNm": f"{NM * snap.worstDeviation_m:.2f}",
        "massAverageNm": f"{NM * mass.worstAverage_m:.1f}", "massDeviationNm": f"{NM * mass.worstDeviation_m:.1f}",
        "averageLimitNm": f"{NM * limit_average:g}", "deviationLimitNm": f"{NM * limit_deviation:g}",
        "accelerationG": f"{p.scan.acceleration_mps2 / 9.81:.0f}", "velocity": f"{p.scan.velocity_mps:g}", "accelerateMs": f"{1e3 * scan.times.accelerate:.0f}",
        "carrierKg": f"{p.carrier.mass_kg:g}", "chuckKg": f"{p.chuck.mass_kg:g}", "modeHz": f"{p.chuck.modeFrequency_Hz:g}", "controlRateKhz": f"{p.control.rate_Hz / 1000:g}",
        "sensorNoiseNm": f"{NM * p.sensor.noise_m:g}", "lorentzN": f"{p.lorentz.forceConstant_NpA:g}", "slitMs": f"{1e3 * scan.times.slit:.0f}",
        "phaseMargin": f"{loop.phaseMargin_deg:.0f}", "gainMargin": f"{loop.gainMargin_dB:.1f}", "crossoverHz": f"{loop.crossover_Hz:.0f}", "sensitivityDb": f"{loop.sensitivityPeak_dB:.1f}",
        "sinePercent": f"{np.ceil(1000 * loop.largestSineDifference) / 10:.1f}", "sineCount": str(len(loop.sine_Hz)), "sineLow": f"{min(loop.sine_Hz):g}", "sineHigh": f"{max(loop.sine_Hz):g}",
        "settleMs": f"{1e3 * p.scan.settle_s:g}", "longestSettleMs": f"{1e3 * max(p.study.settleTimes_s):g}", "fieldTimeMs": f"{1e3 * scan.fieldTime_s:.0f}",
        "rampPeriods": f"{feedforward.defaultRampPeriods:g}", "firstRampPeriods": f"{feedforward.firstRampPeriods:g}", "rampNm": f"{NM * at_default:.2f}", "firstRampNm": f"{NM * feedforward.firstRampDeviation_m:.1f}",
        "rampRatio": f"{feedforward.firstRampDeviation_m / at_default:.0f}", "pathSnapPercent": f"{100 * feedforward.pathSnapShare:.0f}", "uncorrectedNm": f"{NM * feedforward.complianceOnlyDeviation_m:.2f}",
        "slowAverageNm": f"{NM * slow.worstAverage_m:.1f}", "slowOffsetUm": f"{1e6 * slow.offsetPeak_m:.0f}", "offsetUm": f"{1e6 * snap.offsetPeak_m:.0f}", "slowCarrierHz": f"{p.study.firstCarrierCrossover_Hz:g}", "carrierHz": f"{p.control.carrierCrossover_Hz:g}",
        "printScale": str(PRINT_SCALE), "printLineNm": str(PRINT_LINE_NM),
    }

    time_ms = 1e3 * np.atleast_1d(snap.time_s)
    start = 1e3 * scan.times.accelerate
    shown = (time_ms >= start - 4) & (time_ms <= start + 24)
    settle_ms = rounded(1e3 * np.atleast_1d(snap.settle.settle_s), 2)
    frequency = np.atleast_1d(loop.frequency_Hz)
    keep = (frequency >= 10) & (np.arange(frequency.size) % 2 == 0)
    limits = [{"y": NM * limit_average, "label": f"Average limit, {NM * limit_average:g} nm"}, {"y": NM * limit_deviation, "label": f"Deviation limit, {NM * limit_deviation:g} nm"}]
    charts = {
        "error": {"type": "line", "x": rounded(time_ms[shown] - start, 2), "xLabel": "Time since constant speed began, ms", "yLabel": "Position error, nm", "digits": 2, "xDigits": 1,
                  "series": [{"name": "Mass feedforward", "y": rounded(NM * mass.error_m[shown], 3)}, {"name": "Mass and snap feedforward", "y": rounded(NM * snap.error_m[shown], 3)}],
                  "events": [{"x": 1e3 * p.scan.settle_s, "label": "Exposure starts"}], "height": 300},
        "settle": {"type": "line", "x": settle_ms, "xLabel": "Wait before exposure, ms", "yLabel": "Worst error in the field, nm", "digits": 2, "xDigits": 1, "logY": True,
                   "series": [{"name": "Average, without snap", "y": rounded(NM * mass.settle.average_m, 3)}, {"name": "Average, with snap", "y": rounded(NM * snap.settle.average_m, 3)}],
                   "references": limits[:1], "height": 280},
        "ramp": {"type": "line", "x": rounded(feedforward.rampPeriods, 3), "xLabel": "Length of each snap ramp, periods of the 700 Hz mode", "yLabel": "Worst deviation in the field, nm", "digits": 2, "xDigits": 2,
                 "series": [{"name": "Deviation", "y": rounded(NM * feedforward.rampDeviation_m, 3)}], "references": limits[1:], "yRange": [0, 6], "yTicks": [0, 1, 2, 3, 4, 5, 6], "xTicks": [1, 1.5, 2, 2.5, 3], "height": 280},
        "gain": {"type": "line", "x": rounded(100 * factor, 1), "xLabel": "Snap feedforward, percent of the calculated gain", "yLabel": "Worst error in the field, nm", "digits": 2, "xDigits": 0,
                 "series": [{"name": "Average", "y": rounded(NM * average, 3)}, {"name": "Deviation", "y": rounded(NM * deviation, 3)}], "height": 280},
        "loop": {"type": "line", "x": rounded(frequency[keep], 2), "logX": True, "xLabel": "Frequency, Hz", "yLabel": "Magnitude, dB", "digits": 1, "xDigits": 0,
                 "series": [{"name": "Open loop", "y": rounded(np.atleast_1d(loop.loop_dB)[keep], 2)}, {"name": "Sensitivity", "y": rounded(np.atleast_1d(loop.sensitivity_dB)[keep], 2)}],
                 "references": [{"y": 0, "label": "0 dB"}], "xTicks": [10, 100, 1000], "height": 280},
    }
    more_numbers, more_charts, stations = chuck_numbers(load, float(snap.worstAverage_m))
    numbers.update(more_numbers)
    charts.update(more_charts)
    parameters = plain(p)
    parameters.pop("six", None)
    parameters.pop("study")
    step = 20
    extra = {
        **stations,
        "parameters": parameters, "printScale": PRINT_SCALE, "printLineNm": PRINT_LINE_NM,
        "study": {"fieldTime_ms": round(1e3 * float(scan.fieldTime_s), 3), "average_nm": round(NM * float(snap.worstAverage_m), 4), "deviation_nm": round(NM * float(snap.worstDeviation_m), 4)},
        "check": {"every": step, "massError_nm": [float(f"{NM * v:.9g}") for v in np.atleast_1d(mass.error_m)[::step]], "snapError_nm": [float(f"{NM * v:.9g}") for v in np.atleast_1d(snap.error_m)[::step]]},
    }
    write("wafer-stage", site_folder, registry_path, numbers, charts, extra)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
