import pytest

from analysis.rotor_blades.blade_speed_dispersion import complete_cycles


def phase_events() -> list[dict]:
    colors = ["red", "yellow", "blue", "yellow", "red", "yellow", "blue", "yellow", "red"]
    xs = [10, 20, 30, 25, 14, 21, 31, 26, 18]
    return [
        {"color": color, "time_seconds": i / 4, "x_at_y260": x}
        for i, (color, x) in enumerate(zip(colors, xs))
    ]


def test_complete_cycles_do_not_count_overlapping_windows_as_independent() -> None:
    cycles = complete_cycles(phase_events())
    assert len(cycles) == 3
    assert [cycle["used_in_fit"] for cycle in cycles] == [True, False, True]
    assert cycles[0]["rotor_rpm"] == pytest.approx(60)
    assert cycles[0]["spread_y260_pixels"] == pytest.approx(18)


def test_missing_blade_phase_does_not_create_a_slow_alias_cycle() -> None:
    events = phase_events()[:5]
    events[2]["color"] = "yellow"
    with pytest.raises(ValueError, match="No complete cycles"):
        complete_cycles(events)


def test_missing_revolution_gap_is_rejected() -> None:
    events = phase_events()[:5]
    for event in events[2:]:
        event["time_seconds"] += 1
    with pytest.raises(ValueError, match="No complete cycles"):
        complete_cycles(events)


def test_duplicate_timestamps_are_rejected() -> None:
    events = phase_events()
    events[2]["time_seconds"] = events[1]["time_seconds"]
    with pytest.raises(ValueError, match="strictly increasing"):
        complete_cycles(events)
