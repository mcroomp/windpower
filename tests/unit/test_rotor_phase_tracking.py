import numpy as np
import pytest

from analysis.rotor_blades.rotor_phase_tracking import anchored_phase, fit_marker_phase
from analysis.rotor_blades.rotor_video import DECEMBER_SIDE_VIEW, connector_visits
from analysis.rotor_blades.video_rpm_alignment import RpmIntegral


def test_motor_phase_is_locally_anchored_without_extrapolation_or_stop_turns() -> None:
    trace = RpmIntegral.from_samples(np.array([0., 2.]), np.array([600., 600.]))
    anchors = np.array([0., 1.02, 1.6, 2.1])
    phase, cycles = anchored_phase(trace, anchors, np.array([.51, 1.3, 1.8]), 10.)
    assert phase[0] == pytest.approx(.5)
    assert np.isnan(phase[1:]).all()
    assert [cycle["phase_eligible"] for cycle in cycles] == [True, False, False]
    assert cycles[1]["reason"] == "motor_turn_disagreement"
    assert cycles[2]["reason"] == "incomplete_rpm_coverage"


def test_marker_sinusoid_recovers_observed_phase_and_rejects_unbracketed_peak() -> None:
    phase = np.linspace(-.15, .15, 11)
    y = 450 + 60 * (1 - np.cos(2 * np.pi * (phase - .02)))
    fit = fit_marker_phase(phase, y)
    assert fit is not None
    assert fit["delta_turns"] == pytest.approx(.02)
    assert fit["minimum_y"] == pytest.approx(450.)
    assert fit["rmse_pixels"] < 1e-10
    assert fit_marker_phase(phase[7:], y[7:]) is None


def test_marker_fit_does_not_accept_a_prediction_without_image_evidence() -> None:
    assert fit_marker_phase(np.linspace(-.1, .1, 4), np.ones(4) * 450) is None
    phase = np.linspace(-.15, .15, 11)
    y = 450 + 60 * (1 - np.cos(2 * np.pi * phase))
    y[5] += 20
    assert fit_marker_phase(phase, y) is None


def test_passage_counter_ignores_an_unsupported_blue_speck_as_the_peak() -> None:
    rows = [
        {"frame": i, "time_seconds": time, "roots": [
            {"color": "blue", "x": 1035., "y": y, "area": 100, "cyan_supported": i > 0},
        ]}
        for i, (time, y) in enumerate(zip((0., .17, .21, .25, .3, .34, .38), (400, 560, 500, 450, 420, 460, 550)))
    ]
    visits = connector_visits(rows, "blue", DECEMBER_SIDE_VIEW, (400, 450))
    assert len(visits) == 1
    assert visits[0]["time_seconds"] == .3
    assert visits[0]["minimum_y"] == 420
