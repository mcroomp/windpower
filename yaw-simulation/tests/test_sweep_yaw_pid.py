import numpy as np
import pytest

from yaw_simulation.sweep_yaw_pid import select_motor, settling_time


def test_model_selection_uses_the_previous_heldout_envelope_not_training_fit():
    measured = [10, 9, 8, 7, 6, 5, 4, 3, 2, 1]
    report = {
        "models": {"good_training": {}, "good_holdout": {}},
        "measured_mode_first_10s": {"band_RMS_per_second": measured},
        "simulations": {
            "good_training": {"mode_first_10s": {"band_RMS_per_second": measured[:5] + [10] * 5}},
            "good_holdout": {"mode_first_10s": {"band_RMS_per_second": [20] * 5 + measured[5:]}},
        },
    }
    selected, scores = select_motor(report)
    assert selected == "good_holdout"
    assert scores["good_holdout"] == 0


def test_settling_does_not_accept_an_early_quiet_period_before_renewed_ringing():
    time = np.arange(0, 10, 0.01)
    error = np.zeros(len(time))
    error[(time >= 5) & (time < 6)] = 2
    assert settling_time(time, error, 1) == pytest.approx(6)
    error[time > 9.5] = 2
    assert settling_time(time, error, 1) is None


def test_settling_requires_confirmation_and_rejects_nonfinite_data():
    time = np.arange(0, 2, 0.01)
    error = np.where(time < 1.5, 2.0, 0.0)
    assert settling_time(time, error, 1) is None
    error[0] = np.nan
    with pytest.raises(ValueError, match="Invalid settling"):
        settling_time(time, error, 1)
