import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from yaw_simulation.classify_yaw_experiments import (
    VehicleClock,
    dataframe,
    initial_attitude,
    mismatch,
    spectral_metrics,
)


def wxyz(rotation: Rotation) -> np.ndarray:
    return rotation.as_quat()[[3, 0, 1, 2]]


def test_initial_vector_handles_quaternion_sign_and_sideways_attitude():
    attitude = Rotation.from_euler("xyz", [-90, 65, 270], degrees=True)
    q = wxyz(attitude)
    result = initial_attitude([
        {"time": 0, "q": q}, {"time": 1, "q": -q},
        {"time": 4, "q": [1, 0, 0, 0]},
    ])
    assert result is not None
    assert result["samples"] == 2
    assert result["body_z_ned"] == pytest.approx(attitude.as_matrix()[:, 2])
    assert result["spread_p95_deg"] == pytest.approx(0, abs=1e-10)


def test_attitude_mismatch_distinguishes_body_twist_from_axis_tilt():
    actual = Rotation.from_euler("xyz", [-90, -25, 260], degrees=True)
    yaw_target = actual * Rotation.from_rotvec([0, 0, math.radians(12)])
    full, tilt, twist = mismatch(wxyz(actual), wxyz(yaw_target))
    assert full == pytest.approx(12)
    assert tilt == pytest.approx(0, abs=1e-6)
    assert twist == pytest.approx(12)
    tilted_target = actual * Rotation.from_rotvec([math.radians(20), 0, 0])
    assert mismatch(wxyz(actual), wxyz(tilted_target)) == pytest.approx((20, 20, 0))
    assert mismatch(wxyz(actual), -wxyz(yaw_target)) == pytest.approx((12, 0, 12), abs=1e-6)


def test_spectrum_recovers_oscillation_without_bridging_dropouts():
    times = np.r_[np.arange(0, 3, 0.005), np.arange(8, 11, 0.005)]
    values = 10 * np.sin(math.tau * 8.5 * times)
    result = spectral_metrics(times, values)
    assert result is not None
    assert result["peak_hz_3_15"] == pytest.approx(8.5)
    assert result["band_3_15_rms_deg_s"] == pytest.approx(10 / math.sqrt(2), rel=0.02)
    assert result["segments"] == 2
    assert result["clean_seconds"] < 6.1
    assert spectral_metrics(np.arange(20) / 10, np.zeros(20)) is None


def test_dataflash_pid_integrator_changes_do_not_split_sample_rate_streams(
    monkeypatch: pytest.MonkeyPatch,
):
    messages = iter([
        SimpleNamespace(
            TimeUS=1_000_000, get_type=lambda: "PIDY",
            to_dict=lambda: {"TimeUS": 1_000_000, "I": 0.1, "Err": 0.2},
        ),
        SimpleNamespace(
            TimeUS=1_100_000, get_type=lambda: "PIDY",
            to_dict=lambda: {"TimeUS": 1_100_000, "I": 0.15, "Err": 0.25},
        ),
    ])
    reader = SimpleNamespace(recv_msg=lambda: next(messages, None))
    monkeypatch.setattr(
        "yaw_simulation.classify_yaw_experiments.DFReader.DFReader_binary",
        lambda path: reader,
    )
    result = dataframe(Path("fixture.BIN"), VehicleClock([(1, 0, 0)]), 1, [(0, 2)])
    assert list(result["streams"]["PIDY"]) == ["0"]
    assert result["streams"]["PIDY"]["0"]["median_hz"] == pytest.approx(10)
    assert result["active"]["PIDY"]["n"] == 2
