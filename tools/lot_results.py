"""Numbers, charts and station data for the six-direction chuck and the lot (Parts 2 and 3)."""

import math
from types import SimpleNamespace

import numpy as np
from page_export import require, rounded

NM = 1e9
ARROW_SCALE = 6


def load_chuck_results(load):
    six, parameters = load("six")
    lot, _ = load("lot")
    trials = list(np.atleast_1d(six.trials))
    average = NM * np.array([t.average_m for t in trials])
    deviation = NM * np.array([t.deviation_m for t in trials])
    last = average[-5:].max(axis=0)
    first_good = int(np.argmax(average[:, 0] < NM * parameters.limit.movingAverage_m)) + 1
    error = NM * np.asarray(lot.error_m)
    spread = NM * np.asarray(lot.waferSpread_m)
    lot_spread = NM * np.asarray(lot.lotSpread_m)
    limit = NM * parameters.limit.overlay_m
    temperature = np.asarray(lot.temperature_K)
    per_wafer = len(lot.fields)
    at_end = temperature[per_wafer - 1 :: per_wafer]
    servo = float(average[-5:, 0].max())
    heat = float(lot_spread[2])
    total = math.hypot(servo, heat)
    return SimpleNamespace(
        six=six,
        parameters=parameters,
        lot=lot,
        trials=trials,
        average=average,
        deviation=deviation,
        last=last,
        first_good=first_good,
        error=error,
        spread=spread,
        limit=limit,
        temperature=temperature,
        per_wafer=per_wafer,
        at_end=at_end,
        servo=servo,
        heat=heat,
        total=total,
    )


def learning_chart(results):
    return {
        "type": "line",
        "logY": True,
        "markers": True,
        "x": list(range(1, len(results.trials) + 1)),
        "xTicks": list(range(1, len(results.trials) + 1)),
        "xLabel": "Scan",
        "yLabel": "Largest average error, nm",
        "digits": 2,
        "xDigits": 0,
        "series": [
            {"name": f"{name} direction", "y": rounded(results.average[:, k], 3)}
            for k, name in enumerate(("Scan", "Sideways", "Focus"))
        ],
        "references": [
            {
                "y": NM * results.parameters.limit.movingAverage_m,
                "label": f"My limit, {NM * results.parameters.limit.movingAverage_m:g} nm",
            }
        ],
        "height": 280,
    }


def sources_table(results, numbers):
    return {
        "type": "table",
        "columns": ["What the controller gets wrong", "Resulting error"],
        "rows": [
            ["Nothing", f"{NM * results.six.exact.average_m[0]:.2f} nm"],
            [
                f"Balance point, by up to {numbers['centerOffsetMm']} mm",
                f"{NM * results.six.centerOffset.average_m[0]:.1f} nm",
            ],
            [
                f"Weight, by {numbers['massErrorPercent']}%",
                f"{NM * results.six.massError.average_m[0]:.0f} nm",
            ],
            ["Both, after learning", f"{results.last[0]:.2f} nm"],
        ],
    }


def lot_spread_chart(results):
    wafers = np.arange(1, int(results.parameters.lot.wafers) + 1)
    return {
        "type": "line",
        "x": wafers.tolist(),
        "xLabel": "Wafer",
        "yLabel": "Printing error, nm",
        "digits": 2,
        "xDigits": 0,
        "xTicks": [1, 5, 10, 15, 20, 25],
        "series": [
            {"name": "No correction", "y": rounded(results.spread[:, 0], 3)},
            {"name": "Shift, turn and scale", "y": rounded(results.spread[:, 1], 3)},
            {"name": "Bends as well", "y": rounded(results.spread[:, 2], 3)},
        ],
        "references": [{"y": results.limit, "label": f"Limit, {results.limit:g} nm"}],
        "yRange": [0, 5],
        "yTicks": [0, 1, 2, 3, 4, 5],
        "height": 280,
    }


def check_chuck_claims(results):
    marks = 3 * NM * results.parameters.lot.markNoise_m * math.sqrt(20 / (2 * results.per_wafer))
    require(results.six.loopEigenvalue < 1, "the six loops are unstable")
    require(
        results.average[results.first_good - 1 :, 0].max()
        < NM * results.parameters.limit.movingAverage_m,
        "a later scan leaves the limit again; update the text",
    )
    require(
        results.spread[:, 0].max() > results.limit > results.spread[:, 2].max(),
        "the comparison with the overlay limit changed; update the text",
    )
    require(marks < results.heat, "the marks now cost more than the heat")
    require(results.total < results.limit, "the budget no longer closes")


def chuck_numbers_for_text(results):
    return {
        "massErrorPercent": f"{100 * results.parameters.six.massError:g}",
        "massErrorGrams": f"{1000 * results.parameters.six.massError * results.parameters.chuck.mass_kg:.0f}",
        "centerOffsetMm": f"{1e3 * max(abs(v) for v in results.parameters.six.centerOffset_m):g}",
        "sixFirstNm": f"{results.average[0, 0]:.0f}",
        "sixLastNm": f"{results.last[0]:.2f}",
        "sixScans": str(results.first_good),
        "massOnlyNm": f"{NM * results.six.massError.average_m[0]:.0f}",
        "lotWafers": str(int(results.parameters.lot.wafers)),
        "lotWarmMk": f"{1000 * results.temperature[-1]:.0f}",
        "overlayLimitNm": f"{results.limit:g}",
        "rawLastNm": f"{results.spread[-1, 0]:.1f}",
        "linearLastNm": f"{results.spread[-1, 1]:.2f}",
        "cubicLastNm": f"{results.spread[-1, 2]:.2f}",
        "budgetNm": f"{results.total:.2f}",
    }


def chuck_numbers(load, one_axis_average):
    results = load_chuck_results(load)
    check_chuck_claims(results)
    numbers = chuck_numbers_for_text(results)
    time = np.asarray(results.six.time_s)
    exposed = np.flatnonzero(
        (time >= results.six.exposeStart_s) & (time <= results.six.exposeEnd_s)
    )[::4]
    charts = {
        "learning": learning_chart(results),
        "sources": sources_table(results, numbers),
        "lotSpread": lot_spread_chart(results),
        "budget": {
            "type": "table",
            "columns": ["Source", "Printing error"],
            "rows": [
                ["Motion, after learning", f"{results.servo:.2f} nm"],
                ["Heat, after correction", f"{results.heat:.2f} nm"],
                ["Both together", f"{results.total:.2f} nm"],
                ["Limit", f"{results.limit:g} nm"],
            ],
        },
    }
    fields = np.asarray(results.lot.fields)
    stations = {
        "learning": {
            "average": rounded(results.average[:, 0], 3),
            "deviation": rounded(results.deviation[:, 0], 3),
            "time": rounded(1000 * (time[exposed] - results.six.exposeStart_s), 2),
            "error": [rounded(NM * np.asarray(t.error_m)[0, exposed], 2) for t in results.trials],
        },
        "lot": {
            "wafers": int(results.parameters.lot.wafers),
            "limit": results.limit,
            "arrowScale": ARROW_SCALE,
            "fields": [rounded(1000 * f, 1) for f in fields],
            "temperature": rounded(results.at_end, 4),
            "spread": [rounded(results.spread[:, k], 3) for k in range(3)],
            "error": [
                [
                    [
                        [
                            round(float(results.error[n, w, k]), 2),
                            round(float(results.error[results.per_wafer + n, w, k]), 2),
                        ]
                        for n in range(results.per_wafer)
                    ]
                    for w in range(int(results.parameters.lot.wafers))
                ]
                for k in range(3)
            ],
        },
    }
    numbers["arrowScale"] = str(ARROW_SCALE)
    return numbers, charts, stations
