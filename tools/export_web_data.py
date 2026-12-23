"""Writes the wafer stage page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""

import sys
from types import SimpleNamespace

import numpy as np
from lot_results import chuck_numbers
from page_export import load, plain, require, rounded, write

NM = 1e9
PRINT_SCALE = 20
PRINT_LINE_NM = 100


def load_results():
    loop, settings = load("loop")
    scan, _ = load("scan")
    feedforward, _ = load("feedforward")
    mass = scan.mass
    snap = scan.snap
    limit_average = settings.limit.movingAverage_m
    limit_deviation = settings.limit.movingDeviation_m
    factor = np.atleast_1d(feedforward.factor)
    deviation = np.atleast_1d(feedforward.factorDeviation_m)
    return SimpleNamespace(
        loop=loop,
        settings=settings,
        scan=scan,
        feedforward=feedforward,
        mass=mass,
        snap=snap,
        limit_average=limit_average,
        limit_deviation=limit_deviation,
        factor=factor,
        deviation=deviation,
    )


def error_chart(results):
    time_ms = 1e3 * np.atleast_1d(results.snap.time_s)
    start = 1e3 * results.scan.times.accelerate
    shown = (time_ms >= start - 4) & (time_ms <= start + 24)
    return {
        "type": "line",
        "x": rounded(time_ms[shown] - start, 2),
        "xLabel": "Time since constant speed began, ms",
        "yLabel": "Position error, nm",
        "digits": 2,
        "xDigits": 1,
        "series": [
            {"name": "Predicts the force only", "y": rounded(NM * results.mass.error_m[shown], 3)},
            {
                "name": "Also predicts the bending",
                "y": rounded(NM * results.snap.error_m[shown], 3),
            },
        ],
        "events": [{"x": 1e3 * results.settings.scan.settle_s, "label": "Exposure starts"}],
        "height": 300,
    }


def ramp_chart(results):
    limits = [
        {"y": NM * results.limit_average, "label": f"My limit, {NM * results.limit_average:g} nm"},
        {
            "y": NM * results.limit_deviation,
            "label": f"My limit, {NM * results.limit_deviation:g} nm",
        },
    ]
    return {
        "type": "line",
        "x": rounded(results.feedforward.rampPeriods, 3),
        "xLabel": "Length of each speed-up step, in vibrations of the 700 Hz mode",
        "yLabel": "Largest blur, nm",
        "digits": 2,
        "xDigits": 2,
        "series": [
            {"name": "Deviation", "y": rounded(NM * results.feedforward.rampDeviation_m, 3)}
        ],
        "references": limits[1:],
        "yRange": [0, 6],
        "yTicks": [0, 1, 2, 3, 4, 5, 6],
        "xTicks": [1, 1.5, 2, 2.5, 3],
        "height": 280,
    }


def check_claims(results):
    average = np.atleast_1d(results.feedforward.factorAverage_m)
    require(
        results.snap.worstAverage_m <= results.limit_average
        and results.snap.worstDeviation_m <= results.limit_deviation,
        "the scan misses its limits",
    )
    require(
        results.mass.worstAverage_m > results.limit_average
        and results.mass.worstDeviation_m > results.limit_deviation,
        "mass feedforward alone now meets a limit; update the text",
    )
    require(
        np.isinf(results.mass.settle.needed_s) and results.snap.settle.needed_s == 0,
        "the settling comparison changed; update the text",
    )
    require(not results.snap.saturated, "an amplifier saturates in the default scan")
    require(
        abs(results.factor[np.argmin(results.deviation)] - 1) <= 0.13,
        "the best snap gain moved away from the calculated value",
    )
    require(
        0.8 < results.deviation[-1] / results.deviation[0] < 1.25
        and 0.8 < average[-1] / average[0] < 1.25,
        "doubling the snap gain is no longer about as bad as none; update the text",
    )
    require(
        results.scan.feedback.worstAverage_m > 1e-05,
        "feedback alone no longer errs by tens of micrometers",
    )


def numbers_for_text(results):
    slow = results.scan.slowCarrier
    at_default = float(np.atleast_1d(results.deviation)[np.argmin(np.abs(results.factor - 1))])
    return {
        "worstAverageNm": f"{NM * results.snap.worstAverage_m:.2f}",
        "worstDeviationNm": f"{NM * results.snap.worstDeviation_m:.2f}",
        "massAverageNm": f"{NM * results.mass.worstAverage_m:.1f}",
        "massDeviationNm": f"{NM * results.mass.worstDeviation_m:.1f}",
        "averageLimitNm": f"{NM * results.limit_average:g}",
        "deviationLimitNm": f"{NM * results.limit_deviation:g}",
        "accelerationG": f"{results.settings.scan.acceleration_mps2 / 9.81:.0f}",
        "carrierKg": f"{results.settings.carrier.mass_kg:g}",
        "chuckKg": f"{results.settings.chuck.mass_kg:g}",
        "modeHz": f"{results.settings.chuck.modeFrequency_Hz:g}",
        "controlRateKhz": f"{results.settings.control.rate_Hz / 1000:g}",
        "slitMs": f"{1e3 * results.scan.times.slit:.0f}",
        "phaseMargin": f"{results.loop.phaseMargin_deg:.0f}",
        "gainMargin": f"{results.loop.gainMargin_dB:.1f}",
        "sensitivityDb": f"{results.loop.sensitivityPeak_dB:.1f}",
        "sinePercent": f"{np.ceil(1000 * results.loop.largestSineDifference) / 10:.1f}",
        "rampPeriods": f"{results.feedforward.defaultRampPeriods:g}",
        "firstRampPeriods": f"{results.feedforward.firstRampPeriods:g}",
        "rampNm": f"{NM * at_default:.2f}",
        "firstRampNm": f"{NM * results.feedforward.firstRampDeviation_m:.1f}",
        "rampRatio": f"{results.feedforward.firstRampDeviation_m / at_default:.0f}",
        "slowAverageNm": f"{NM * slow.worstAverage_m:.1f}",
        "slowOffsetUm": f"{1e6 * slow.offsetPeak_m:.0f}",
        "printScale": str(PRINT_SCALE),
        "printLineNm": str(PRINT_LINE_NM),
    }


def main(site_folder, registry_path):
    results = load_results()
    check_claims(results)
    numbers = numbers_for_text(results)
    charts = {"error": error_chart(results), "ramp": ramp_chart(results)}
    more_numbers, more_charts, stations = chuck_numbers(load, float(results.snap.worstAverage_m))
    numbers.update(more_numbers)
    charts.update(more_charts)
    parameters = plain(results.settings)
    parameters.pop("six", None)
    parameters.pop("study")
    step = 20
    extra = {
        **stations,
        "parameters": parameters,
        "printScale": PRINT_SCALE,
        "printLineNm": PRINT_LINE_NM,
        "study": {
            "fieldTime_ms": round(1e3 * float(results.scan.fieldTime_s), 3),
            "average_nm": round(NM * float(results.snap.worstAverage_m), 4),
            "deviation_nm": round(NM * float(results.snap.worstDeviation_m), 4),
        },
        "check": {
            "every": step,
            "massError_nm": [
                float(f"{NM * v:.9g}") for v in np.atleast_1d(results.mass.error_m)[::step]
            ],
            "snapError_nm": [
                float(f"{NM * v:.9g}") for v in np.atleast_1d(results.snap.error_m)[::step]
            ],
        },
    }
    write("wafer-stage", site_folder, registry_path, numbers, charts, extra)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
