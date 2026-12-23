"""Numbers, charts and station data for the six-direction chuck and the lot (Parts 2 and 3)."""
import math

import numpy as np

from page_export import require, rounded

NM = 1e9
ARROW_SCALE = 6


def chuck_numbers(load, one_axis_average):
    six, p = load("six")
    lot, _ = load("lot")
    trials = list(np.atleast_1d(six.trials))
    average = NM * np.array([t.average_m for t in trials])
    deviation = NM * np.array([t.deviation_m for t in trials])
    last = average[-5:].max(axis=0)
    first_good = int(np.argmax(average[:, 0] < NM * p.limit.movingAverage_m)) + 1
    require(six.loopEigenvalue < 1, "the six loops are unstable")
    require(average[first_good - 1:, 0].max() < NM * p.limit.movingAverage_m, "a later scan leaves the limit again; update the text")
    sensitivity = 20 * np.log10(np.asarray(six.sensitivity).max(axis=1))

    error = NM * np.asarray(lot.error_m)
    spread = NM * np.asarray(lot.waferSpread_m)
    lot_spread = NM * np.asarray(lot.lotSpread_m)
    limit = NM * p.limit.overlay_m
    require(spread[:, 0].max() > limit > spread[:, 2].max(), "the comparison with the overlay limit changed; update the text")
    first_over = int(np.argmax(spread[:, 0] > limit)) + 1
    temperature = np.asarray(lot.temperature_K)
    per_wafer = len(lot.fields)
    at_end = temperature[per_wafer - 1::per_wafer]

    servo = float(average[-5:, 0].max())
    heat = float(lot_spread[2])
    drift = NM * float(lot.driftSpread_m)
    marks = 3 * NM * p.lot.markNoise_m * math.sqrt(20 / (2 * per_wafer))
    require(marks < heat, "the marks now cost more than the heat")
    total = math.hypot(servo, heat)
    require(total < limit, "the budget no longer closes")
    numbers = {
        "plateHz": ", ".join(f"{f:.0f}" for f in six.modes_Hz[:3]), "massErrorPercent": f"{100 * p.six.massError:g}", "massErrorGrams": f"{1000 * p.six.massError * p.chuck.mass_kg:.0f}", "centerOffsetMm": f"{1e3 * max(abs(v) for v in p.six.centerOffset_m):g}",
        "sixFirstNm": f"{average[0, 0]:.0f}", "sixLastNm": f"{last[0]:.2f}", "sixLastYNm": f"{last[1]:.2f}", "sixLastZNm": f"{last[2]:.2f}", "sixScans": str(first_good), "learnScans": str(len(trials)),
        "exactNm": f"{NM * six.exact.average_m[0]:.2f}", "offsetOnlyNm": f"{NM * six.centerOffset.average_m[0]:.0f}", "massOnlyNm": f"{NM * six.massError.average_m[0]:.0f}",
        "worstTiltDb": f"{sensitivity.max():.1f}", "planarDb": f"{sensitivity[0]:.1f}", "learnBandHz": f"{p.learning.bandwidth_Hz:g}", "learnGain": f"{100 * p.learning.gain:g}",
        "lotWafers": str(int(p.lot.wafers)), "lotFields": str(per_wafer), "lotFieldCount": f"{per_wafer * int(p.lot.wafers):,}", "lotMinutes": f"{lot.time_s[-1] / 60:.1f}", "lotWarmMk": f"{1000 * temperature[-1]:.0f}",
        "coilW": f"{lot.coilHeat_W:.1f}", "exposureW": f"{lot.exposureHeat_W:.2f}", "overlayLimitNm": f"{limit:g}", "rawLastNm": f"{spread[-1, 0]:.1f}", "rawFirstOver": str(first_over),
        "linearLastNm": f"{spread[-1, 1]:.2f}", "cubicLastNm": f"{spread[-1, 2]:.2f}", "linearFirstNm": f"{spread[0, 1]:.2f}", "cubicFirstNm": f"{spread[0, 2]:.2f}",
        "rawLotNm": f"{lot_spread[0]:.2f}", "linearLotNm": f"{lot_spread[1]:.2f}", "cubicLotNm": f"{lot_spread[2]:.2f}", "modelLotNm": f"{lot_spread[3]:.2f}", "markNm": f"{NM * p.lot.markNoise_m:g}",
        "driftNm": f"{drift:.2f}", "budgetNm": f"{total:.2f}", "servoNm": f"{servo:.2f}", "expansion": "10⁻⁷",
    }
    time = np.asarray(six.time_s)
    exposed = np.flatnonzero((time >= six.exposeStart_s) & (time <= six.exposeEnd_s))[::4]
    wafers = np.arange(1, int(p.lot.wafers) + 1)
    charts = {
        "learning": {"type": "line", "logY": True, "markers": True, "x": list(range(1, len(trials) + 1)), "xTicks": list(range(1, len(trials) + 1)), "xLabel": "Scan", "yLabel": "Worst average error, nm", "digits": 2, "xDigits": 0,
                     "series": [{"name": f"{name} direction", "y": rounded(average[:, k], 3)} for k, name in enumerate(("Scan", "Sideways", "Focus"))],
                     "references": [{"y": NM * p.limit.movingAverage_m, "label": f"Average limit, {NM * p.limit.movingAverage_m:g} nm"}], "height": 280},
        "sources": {"type": "table", "columns": ["What the feedforward gets wrong", "Worst average in the scan direction"],
                    "rows": [["Nothing", f"{NM * six.exact.average_m[0]:.2f} nm"], [f"Center of mass, by up to {numbers['centerOffsetMm']} mm", f"{NM * six.centerOffset.average_m[0]:.1f} nm"],
                             [f"Mass, by {numbers['massErrorPercent']}%", f"{NM * six.massError.average_m[0]:.0f} nm"], ["Both, after learning", f"{last[0]:.2f} nm"]]},
        "lotSpread": {"type": "line", "x": wafers.tolist(), "xLabel": "Wafer", "yLabel": "Overlay error, three standard deviations, nm", "digits": 2, "xDigits": 0, "xTicks": [1, 5, 10, 15, 20, 25],
                      "series": [{"name": "No correction", "y": rounded(spread[:, 0], 3)}, {"name": "Shift, turn and scale", "y": rounded(spread[:, 1], 3)}, {"name": "Third-order alignment", "y": rounded(spread[:, 2], 3)}],
                      "references": [{"y": limit, "label": f"Limit, {limit:g} nm"}], "yRange": [0, 5], "yTicks": [0, 1, 2, 3, 4, 5], "height": 280},
        "budget": {"type": "table", "columns": ["Source", "Overlay error, three standard deviations"],
                   "rows": [["Stage error left after learning, taken at its worst average", f"{servo:.2f} nm"], ["Heat, sensor drift and mark noise left after alignment", f"{heat:.2f} nm"], ["Together, added as squares", f"{total:.2f} nm"], ["Limit", f"{limit:g} nm"]]},
    }
    fields = np.asarray(lot.fields)
    stations = {
        "learning": {"average": rounded(average[:, 0], 3), "deviation": rounded(deviation[:, 0], 3), "time": rounded(1000 * (time[exposed] - six.exposeStart_s), 2),
                     "error": [rounded(NM * np.asarray(t.error_m)[0, exposed], 2) for t in trials]},
        "lot": {"wafers": int(p.lot.wafers), "limit": limit, "arrowScale": ARROW_SCALE, "fields": [rounded(1000 * f, 1) for f in fields], "temperature": rounded(at_end, 4),
                "spread": [rounded(spread[:, k], 3) for k in range(3)],
                "error": [[[[round(float(error[n, w, k]), 2), round(float(error[per_wafer + n, w, k]), 2)] for n in range(per_wafer)] for w in range(int(p.lot.wafers))] for k in range(3)]},
    }
    numbers["arrowScale"] = str(ARROW_SCALE)
    return numbers, charts, stations
