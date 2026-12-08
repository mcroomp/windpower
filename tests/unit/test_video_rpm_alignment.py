import json
from pathlib import Path

import numpy as np
import pytest

from analysis.rotor_blades.video_rpm_alignment import RpmIntegral, fit_sync, read_rpm_export


def test_rpm_integral_integrates_ramps_between_samples() -> None:
    trace = RpmIntegral.from_samples(np.array([0., 2.]), np.array([0., 120.]))
    assert trace.at(np.array([0., 1., 2.])).tolist() == pytest.approx([0., .5, 2.])
    assert trace.between(np.array([0.]), np.array([1.]), .5)[0] == pytest.approx(1.)


@pytest.mark.parametrize("query", [-.01, 2.01])
def test_rpm_integral_rejects_extrapolation(query: float) -> None:
    trace = RpmIntegral.from_samples(np.array([0., 2.]), np.array([60., 60.]))
    with pytest.raises(ValueError, match="outside recorded"):
        trace.at(np.array([query]))


def test_alignment_recovers_offset_with_a_supplied_conversion() -> None:
    ratio, offset = 10.88, 1.23
    time = np.linspace(0, 70, 701)
    trace = RpmIntegral.from_samples(time, ratio * 60 * (.8 + .04 * (time - offset)))
    phase = np.arange(12, 41)
    passages = (-.8 + np.sqrt(.64 + .08 * phase)) / .04
    fit = fit_sync(trace, passages[:-1], passages[1:], ratio)
    assert fit["telemetry_seconds_equals_video_seconds_plus"] == pytest.approx(offset)
    assert fit["relative_cycle_rmse_percent"] == pytest.approx(0, abs=1e-10)


def test_export_reader_rejects_a_truncated_record_set(tmp_path: Path) -> None:
    path = tmp_path / "mavlog.json"
    header = '{"experiment":{"started_at_ns":1000000000},"records":[\n'
    row = {
        "ingest_time_ns": 2000000000,
        "data": {"direction": "rx", "system_id": 1, "component_id": 1,
                 "message_name": "RPM", "fields": {"rpm1": 60}},
    }
    path.write_text(header + json.dumps(row) + '\n],"record_count":2}\n', encoding="utf-8")
    with pytest.raises(ValueError, match="Incomplete export"):
        read_rpm_export(path)
