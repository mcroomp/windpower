import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from yaw_simulation.reproduce_yaw_motor import (
    Motor,
    Segment,
    captured_observer,
    driven_motor,
    fit_motor,
    metrics,
    motor_residuals,
    segments,
    simulate,
)

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def parameters() -> dict[str, float]:
    return {
        "SCHED_LOOP_RATE": 400, "INS_GYRO_FILTER": 20,
        "ATC_ANG_YAW_P": 4.5, "ATC_ACC_Y_MAX": 270, "ATC_RATE_Y_MAX": 0,
        "ATC_RAT_YAW_P": 0.12, "ATC_RAT_YAW_I": 0.018,
        "ATC_RAT_YAW_D": 0, "ATC_RAT_YAW_FF": 0, "ATC_RAT_YAW_IMAX": 0.7,
        "ATC_RAT_YAW_FLTT": 20, "ATC_RAT_YAW_FLTE": 20, "ATC_RAT_YAW_FLTD": 10,
        "RAWES_YAW_SLP": 0, "RAWES_YFF_TAU": 0.3, "RAWES_YFF_MAX": 0.7,
    }


def test_fitted_motor_predicts_unseen_commands():
    model = Motor(1500, 0.4, 0.045, 0.14, 0.025)
    time = np.arange(0, 8, 0.0025)
    rng = np.random.default_rng(42)
    training = np.repeat(rng.choice([0, 0, 0.02, 0.06, 0.12], 40), 80)
    heldout = np.repeat(rng.choice([0, 0, 0.04, 0.08, 0.16], 40), 80)

    def recording(command: np.ndarray) -> Segment:
        seed = Segment(time, command, np.full(len(time), 250.0))
        return Segment(time, command, driven_motor(model, seed))

    fitted, _ = fit_motor([recording(training)])
    residual = motor_residuals(fitted, [recording(heldout)])
    assert np.sqrt(np.mean(residual**2)) < 0.5
    assert fitted.delay_s == pytest.approx(model.delay_s, abs=0.001)
    assert fitted.coast_tau_s == pytest.approx(model.coast_tau_s, rel=0.03)


def test_fractional_delay_preserves_distinct_powered_and_coasting_intervals():
    model = Motor(1500, 0.4, 0.045, 0.14, 0.02625)
    time = np.arange(0, 1, 0.0025)
    command = np.where((time >= 0.2) & (time < 0.5), 0.1, 0)
    output = driven_motor(model, Segment(time, command, np.zeros(len(time))))
    start, stop = 0.2 + model.delay_s, 0.5 + model.delay_s
    target = model.scale_rpm * 0.1**model.exponent
    peak = target * (1 - math.exp(-(stop - start) / model.drive_tau_s))
    expected = np.where(
        time < start, 0,
        np.where(time < stop, target * (1 - np.exp(-(time - start) / model.drive_tau_s)),
                 peak * np.exp(-(time - stop) / model.coast_tau_s)),
    )
    np.testing.assert_allclose(output, expected, atol=1e-8)


def test_unforced_loop_develops_bias_and_loses_oscillation_without_delay(parameters: dict[str, float]):
    model = Motor(1577, 0.39, 0.049, 0.139, 0.027)
    script = ROOT / "scripts" / "rawes.lua"

    def run(motor: Motor) -> dict:
        result = simulate(
            motor, parameters, captured_observer(script, parameters, 0.025),
            rpm_balance=269, yaw_deg_s_per_rpm=0.72, trim_seed=0.025, duration_s=18,
        )
        return metrics(result[result[:, 0] >= 10])

    delayed = run(model)
    immediate = run(replace(model, delay_s=0))
    assert delayed["yaw_std_deg_s"] > 30
    assert delayed["off_fraction"] > 0.5
    assert delayed["heading_mean_deg"] > 5
    assert 4 < delayed["peak_hz"] < 10
    assert immediate["yaw_std_deg_s"] < 0.1
    assert immediate["off_fraction"] == 0


def test_motor_fit_segments_do_not_bridge_missing_command_history():
    time = np.arange(0, 4, 0.0025)
    keep = (time < 1.5) | (time > 2.0)
    servo = np.column_stack([time[keep], np.full(keep.sum(), 1050)])
    esc = np.column_stack([time, np.zeros(len(time)), np.full(len(time), 250)])
    sections = segments(servo, esc, 0, 4, 0.0025)
    assert len(sections) == 2
    assert all(not (part.time[0] < 1.5 and part.time[-1] > 2) for part in sections)


def test_observer_executes_the_selected_capture_not_checkout(tmp_path: Path, parameters: dict[str, float]):
    script = tmp_path / "captured.lua"
    script.write_text(
        "local function yaw_trim_step(dt, u, psi_dot)\n"
        " return math.min(YFF_MAX, _yaw_ff_trim + dt * (u - psi_dot / YFF_A))\n"
        "end\nlocal function yaw_output_throttle()\nend\n",
        encoding="utf-8",
    )
    observer = captured_observer(script, parameters, 0.2)
    expected = 0.2 + 0.01 * (0.3 - 0.1 / (0.504 * 1000 * math.tau / 60))
    assert observer(0.3, 0.1) == pytest.approx(expected)
