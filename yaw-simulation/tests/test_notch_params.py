import math

import numpy as np
import pytest
from scipy import signal

from arduloop.pid import AC_PID
from yaw_simulation.notch_params import rate_axis_params


@pytest.fixture
def yaw_params() -> dict[str, float]:
    return {
        f"ATC_RAT_YAW_{name}": value
        for name, value in {
            "P": 1.0, "I": 0.0, "D": 0.0, "FF": 0.0, "IMAX": 0.7,
            "FLTT": 0.0, "FLTE": 0.0, "FLTD": 0.0,
        }.items()
    } | {"FILT1_TYPE": 1, "FILT1_NOTCH_FREQ": 8.8, "FILT1_NOTCH_Q": 4.0, "FILT1_NOTCH_ATT": 30.0}


@pytest.mark.parametrize("kind", ["NTF", "NEF"])
@pytest.mark.parametrize("center,quality,attenuation_db", [(7.0, 1.0, 5.0), (8.8, 4.0, 30.0)])
def test_ap_notch_bank_matches_firmware_bandwidth_amplitude_and_phase(
    yaw_params: dict[str, float], kind: str, center: float, quality: float, attenuation_db: float,
):
    params = rate_axis_params(yaw_params | {
        f"ATC_RAT_YAW_{kind}": 1, "FILT1_NOTCH_FREQ": center,
        "FILT1_NOTCH_Q": quality, "FILT1_NOTCH_ATT": attenuation_db,
    }, "YAW")
    pid = AC_PID(params, 400)
    time = np.arange(2400) / 400
    error = (
        0.3 * np.sin(math.tau * 7.1 * time)
        + 0.2 * np.sin(math.tau * 8.8 * time)
        + 0.1 * np.sin(math.tau * 10.4 * time)
    )
    actual = [
        pid.update_all(float(x) if kind == "NTF" else 0,
                       -float(x) if kind == "NEF" else 0, 1 / 400)
        for x in error
    ]
    omega = math.tau * center / 400
    bandwidth = center / quality
    octaves = 2 * math.log2(center / (center - bandwidth / 2))
    internal_quality = math.sqrt(2**octaves) / (2**octaves - 1)
    alpha = math.sin(omega) / (2 * internal_quality)
    attenuation = 10 ** (-attenuation_db / 40)
    expected = signal.lfilter(
        [1 + alpha * attenuation**2, -2 * math.cos(omega), 1 - alpha * attenuation**2],
        [1 + alpha, -2 * math.cos(omega), 1 - alpha],
        error,
    )
    np.testing.assert_allclose(actual, expected, rtol=3e-10, atol=5e-12)


@pytest.mark.parametrize("change", [
    {"ATC_RAT_YAW_NEF": 1.5},
    {"ATC_RAT_YAW_NEF": 9},
    {"FILT1_TYPE": 0},
    {"FILT1_NOTCH_Q": 0},
    {"FILT1_NOTCH_Q": 0.5},
    {"FILT1_NOTCH_FREQ": math.nan},
    {"FILT1_NOTCH_ATT": -1},
])
def test_selected_invalid_notch_cannot_silently_run_unfiltered(
    yaw_params: dict[str, float], change: dict[str, float],
):
    with pytest.raises(ValueError):
        rate_axis_params(yaw_params | {"ATC_RAT_YAW_NEF": 1} | change, "YAW")
