import numpy as np
import pytest

from analysis.rotor_blades.blade_rpm_response import correlate_events, fit_blade_curve
from analysis.rotor_blades.video_rpm_alignment import RpmIntegral


def test_blade_rpm_uses_centered_time_weighted_motor_speed_and_conversion() -> None:
    trace = RpmIntegral.from_samples(np.array([0., 2.]), np.array([0., 120.]))
    events = [{"time_seconds": 1., "blade": "red", "x_at_y260": 900.}]
    row, = correlate_events(events, trace, 10.88, 1.5)
    assert row["mean_motor_rpm"] == pytest.approx(60)
    assert row["rotor_rpm"] == pytest.approx(60 / 10.88)
    assert row["x_at_y260_pixels"] == 900.
    assert row["used_in_plot"]


def test_blade_exclusions_are_preserved_without_assigning_unresolved_yellow() -> None:
    trace = RpmIntegral.from_samples(np.array([0., 2.]), np.array([600., 600.]))
    events = [
        {"time_seconds": .1, "blade": "blue", "x_at_y260": 900.},
        {"time_seconds": 1., "blade": "yellow_unresolved", "x_at_y260": 910.},
        {"time_seconds": 1.5, "blade": "red", "x_at_y260": None},
    ]
    rows = correlate_events(events, trace, 10., 1.2)
    assert len(rows) == 3
    assert not any(row["used_in_plot"] for row in rows)
    assert rows[0]["rotor_rpm"] is None
    assert rows[0]["exclusion_reasons"] == "incomplete_rpm_window"
    assert rows[1]["blade"] == "yellow_unresolved"
    assert rows[1]["exclusion_reasons"] == "unresolved_blade_identity"
    assert rows[1]["rotor_rpm"] == pytest.approx(60.)
    assert rows[2]["exclusion_reasons"] == "missing_y260_position"


def test_observed_positions_with_unreliable_motor_phase_are_retained_but_not_fitted() -> None:
    trace = RpmIntegral.from_samples(np.array([0., 2.]), np.array([600., 600.]))
    event = {"time_seconds": 1., "blade": "red", "x_at_y260": 900., "rpm_phase_eligible": False,
             "root_reference_x_pixels": 910.}
    row, = correlate_events([event], trace, 10., 1.5)
    assert not row["used_in_plot"]
    assert row["exclusion_reasons"] == "inconsistent_motor_turns"
    assert row["x_at_y260_pixels"] == 900.
    assert row["root_relative_offset_pixels"] == -10.


def test_blade_curve_recovers_a_quadratic_without_using_excluded_positions() -> None:
    rows = [
        {"rotor_rpm": rpm, "x_at_y260_pixels": .02 * rpm ** 2 - .8 * rpm + 920, "used_in_plot": True}
        for rpm in (20., 30., 40., 50., 60.)
    ]
    rows.append({"rotor_rpm": 100., "x_at_y260_pixels": -1000., "used_in_plot": False})
    model = fit_blade_curve(rows)
    assert model["samples"] == 5
    assert model["quadratic_pixels_per_rpm_squared"] == pytest.approx(.02)
    assert model["linear_pixels_per_rpm"] == pytest.approx(-.8)
    assert model["intercept_pixels"] == pytest.approx(920)
    assert model["r_squared"] == pytest.approx(1)
    assert model["residual_rmse_pixels"] == pytest.approx(0, abs=1e-10)
    assert (model["rotor_rpm_min"], model["rotor_rpm_max"]) == (20., 60.)


@pytest.mark.parametrize("rpm", [(20., 30., 40.), (20., 20., 30., 30.)])
def test_blade_curve_rejects_insufficient_support(rpm: tuple[float, ...]) -> None:
    rows = [{"rotor_rpm": speed, "x_at_y260_pixels": 900. + i, "used_in_plot": True}
            for i, speed in enumerate(rpm)]
    with pytest.raises(ValueError, match="four accepted|three distinct"):
        fit_blade_curve(rows)
