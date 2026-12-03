import math
from pathlib import Path

import numpy as np
import pytest

from yaw_simulation.reproduce_yaw_motor import (
    Segment,
    YawInitialState,
    captured_observer,
    driven_motor,
    simulate,
)
from yaw_simulation.reproduce_yaw_ringdown import LocalMotor, fit_ringdown, mode_features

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


def test_steady_initial_output_history_prevents_an_artificial_motor_off_kick(parameters: dict[str, float]):
    motor = LocalMotor(640, 2800, 0.14, 0.05, 0.02375)
    trace = simulate(
        motor, parameters, lambda u, gyro: 0.14,
        rpm_balance=640, yaw_deg_s_per_rpm=0.6, trim_seed=0.14,
        initial=YawInitialState(command=0.14, filtered_error_rad_s=0), duration_s=1,
    )
    np.testing.assert_allclose(trace[:, 1], 0, atol=1e-12)
    np.testing.assert_allclose(trace[:, 2], 0.14, atol=1e-12)
    np.testing.assert_allclose(trace[:, 4], 640, atol=1e-12)


def test_command_driven_motor_applies_slow_load_ramp_once():
    motor = LocalMotor(640, 2800, 0.14, 0.05, 0)
    dt, ramp = 0.0025, 0.002
    time = np.arange(0, 2, dt)
    result = driven_motor(
        motor, Segment(time, np.full(len(time), 0.14), np.full(len(time), 640)),
        load_ramp_per_s=ramp,
    )
    decay = math.exp(-dt / motor.tau_s)
    ticks = np.arange(len(time))
    expected = 640 - motor.gain_rpm_per_command * ramp * dt * (
        ticks - (1 - decay**ticks) / (1 - decay))
    np.testing.assert_allclose(result, expected, atol=1e-8)


def test_gyro_noise_is_measurement_only_and_zero_i_does_not_preserve_a_stale_integrator(parameters: dict[str, float]):
    motor = LocalMotor(640, 2800, 0.14, 0.05, 0)
    gains = parameters | {"ATC_RAT_YAW_P": 0, "ATC_RAT_YAW_I": 0}
    noise = np.random.default_rng(42).normal(0, 0.2, 400)
    trace = simulate(
        motor, gains, lambda u, gyro: 0.14,
        rpm_balance=640, yaw_deg_s_per_rpm=0.6, trim_seed=0.14,
        initial=YawInitialState(command=0.14, integral=0.01), duration_s=1,
        fixed_trim=True, gyro_noise_deg_s=noise,
    )
    np.testing.assert_allclose(trace[:, 1], noise, atol=1e-12)
    np.testing.assert_allclose(trace[:, 5], 0, atol=1e-12)
    np.testing.assert_allclose(trace[:, 2], 0.14, atol=1e-12)
    with pytest.raises(ValueError, match="Gyro noise"):
        simulate(motor, gains, lambda u, gyro: 0.14, rpm_balance=640,
                 yaw_deg_s_per_rpm=0.6, trim_seed=0.14, duration_s=1,
                 gyro_noise_deg_s=np.zeros(10))


def test_ringdown_features_separate_the_fundamental_from_a_harmonic():
    time = np.arange(0, 10, 0.0025)
    yaw = np.exp(-0.15 * time) * (
        15 * np.sin(math.tau * 8.7 * time) + 5 * np.cos(math.tau * 17.4 * time)) + 0.1 * time
    measured = mode_features(time, yaw, 400)
    assert measured["frequency_hz"] == pytest.approx(8.7, abs=0.1)
    assert measured["envelope_decay_per_s"] == pytest.approx(0.15, abs=0.03)
    assert len(measured["band_RMS_per_second"]) == 10


def test_ringdown_training_calibration_predicts_unseen_decay(parameters: dict[str, float]):
    truth = LocalMotor(639, 2840, 0.136, 0.05, 0.0237)
    script = ROOT / "scripts" / "rawes.lua"
    initial = YawInitialState(
        heading_deg=0.09, rate_deg_s=15, command=0.158, integral=0.0019,
        filtered_error_rad_s=0.15, target_rate_deg_s=-0.4,
    )
    seed, ramp, coupling = 0.136, 0.002, 0.568
    recorded = simulate(
        truth, parameters, captured_observer(script, parameters, seed),
        rpm_balance=639, yaw_deg_s_per_rpm=coupling, trim_seed=seed,
        initial=initial, load_ramp_per_s=ramp, duration_s=10,
    )
    train = recorded[recorded[:, 0] < 5]
    fitted, independent, _ = fit_ringdown(
        parameters, script, initial, seed, 639, coupling, 0.136, ramp,
        mode_features(train[:, 0], train[:, 1], 400), 0.05,
    )
    assert fitted.delay_s == pytest.approx(truth.delay_s, abs=0.0005)
    observed_holdout = recorded[recorded[:, 0] >= 5, 1]
    predicted_holdout = independent[(independent[:, 0] >= 5) & (independent[:, 0] < 10), 1]
    assert predicted_holdout.std() == pytest.approx(observed_holdout.std(), rel=0.05)
