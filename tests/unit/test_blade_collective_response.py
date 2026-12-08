from analysis.rotor_blades.blade_collective_response import associate_collective, steady_rpm_bands


def test_steady_rpm_windows_require_duration_and_ten_rotations() -> None:
    rows = [{"receipt_elapsed_s": str(i), "motor_rpm_median": "600"} for i in range(20)]
    bands = steady_rpm_bands(rows)
    assert len(bands) == 1
    assert bands[0]["windows"][0]["duration_seconds"] == 20
    assert bands[0]["windows"][0]["estimated_turns_from_second_medians"] > 10
    assert steady_rpm_bands(rows[:11]) == []
    assert steady_rpm_bands([{**row, "motor_rpm_median": "150"} for row in rows]) == []


def test_collective_association_rejects_transients_inactive_and_remote_output() -> None:
    outputs = [
        {"receipt_elapsed_s": str(t), "commanded_RAWES_THR": ".5" if t < 5 else ".8",
         "output_collective_reconstructed_fraction": ".5" if t < 5 else ".8",
         "active_passive_hold": "False" if t == 4 else "True"}
        for t in (0., 1., 2., 3., 4., 5., 6., 7., 8.)
    ]
    measurements = [
        {"video_seconds": str(t), "used_in_plot": "True", "mean_motor_rpm": "600",
         "x_at_y260_pixels": "1030", "root_relative_offset_pixels": "-5", "rotor_rpm": "55"}
        for t in (1., 3., 4., 5., 6., 7., 8.1, 9.)
    ]
    bands = [{"motor_rpm_center": 600., "windows": [{"start_receipt_seconds": 0, "end_receipt_seconds": 20}]}]
    rows = associate_collective(measurements, outputs, bands, 0.)
    assert [row["collective_eligible"] for row in rows] == [False, True, False, False, False, True, False, False]
    assert "inactive_or_unconfirmed_hold" in rows[2]["collective_exclusion_reasons"]
    assert "no_nearby_servo_output" in rows[-1]["collective_exclusion_reasons"]
    assert rows[-1]["x_at_y260_pixels"] == 1030.
    robust = {t: {"threshold_robust_within_two_pixels": "True" if t == 3 else "False",
                  "threshold_position_range_pixels": "1" if t == 3 else "3"}
              for t in (3., 7.)}
    filtered = associate_collective(measurements, outputs, bands, 0., robust)
    assert filtered[1]["collective_eligible"]
    assert not filtered[5]["collective_eligible"]
    assert filtered[5]["settled_steady_eligible_before_threshold_validation"]
    assert "segmentation_not_threshold_robust" in filtered[5]["collective_exclusion_reasons"]
    assert "no_nearby_servo_output" in filtered[-2]["collective_exclusion_reasons"]
