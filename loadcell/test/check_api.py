"""Bench-test a real load-cell ESP32 API, restoring saved configuration on exit."""

import argparse
from datetime import datetime, timedelta, UTC
import json
from pathlib import Path
import socket
import time
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

import serial


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device_url", help="ESP32 configuration origin, including port 88")
    parser.add_argument("--csv-port", type=int, help="Port of a running LinkHub CSV receiver on this host")
    parser.add_argument("--serial-port", help="Identified ESP32 USB port; enables reboot/persistence check")
    parser.add_argument("--log-dir", type=Path, help="Save boot, delivery, and clock snapshots here")
    args = parser.parse_args()
    if args.serial_port and args.csv_port is None:
        parser.error("--serial-port requires --csv-port")
    if args.csv_port is not None and not 1 <= args.csv_port <= 65535:
        parser.error("--csv-port must be in 1..65535")
    origin = args.device_url.rstrip("/")

    def request(path: str, method: str = "GET", body: object = None) -> tuple[int, dict]:
        data = None if body is None else json.dumps(body).encode()
        headers = {} if body is None else {"Content-Type": "application/json"}
        command = Request(origin + path, data=data, headers=headers, method=method)
        try:
            response = urlopen(command, timeout=15)
        except HTTPError as error:
            with error:
                return error.code, json.load(error)
        with response:
            return response.status, json.load(response)

    def get(path: str) -> dict:
        code, result = request(path)
        assert code == 200, (path, code, result)
        return result

    def patch(body: dict) -> int:
        code, result = request("/api/config", "PATCH", body)
        assert code in (200, 202), (code, result)
        return result["revision"]

    def wait_applied(revision: int) -> dict:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            status = get("/api/status")
            if status["applied_revision"] == revision and not status["config_pending"]:
                return status
            time.sleep(0.1)
        raise TimeoutError(f"Configuration {revision} did not apply: {status}")

    baseline = get("/api/config")
    capabilities = get("/api/capabilities")
    assert capabilities["settle_ms"]["min"] == 0
    assert capabilities["settle_ms"]["max"] == 4294967295
    initial_revision = get("/api/status")["requested_revision"]
    code, unchanged = request("/api/config", "PATCH", baseline)
    assert code == 200 and unchanged == {"changed": False, "revision": initial_revision}
    print("PASS: capabilities and no-op configuration", flush=True)

    for invalid in (
        {"sample_interval_ms": 0},
        {"amplifiers": {"A": {"settle_ms": -1}}},
        {"amplifiers": {"A": {"settle_ms": 4294967296}}},
        {"amplifiers": {"A": {"settle_ms": 1.5}}},
        {"amplifiers": {"A": {"settle_ms": True}}},
        {"amplifiers": {"A": {"inputs": [{"channel": "B", "gain": 128}]}}},
        {"amplifiers": {"A": {"inputs": [{"channel": "A", "gain": 64}]}, "C": {}}},
    ):
        code, result = request("/api/config", "PATCH", invalid)
        assert code == 400 and result.get("error"), (invalid, code, result)
        assert get("/api/config") == baseline
        assert get("/api/status")["requested_revision"] == initial_revision
    print("PASS: invalid updates leave all settings and revision unchanged", flush=True)

    try:
        revision = patch({
            "amplifiers": {
                "A": {"inputs": [], "settle_ms": 0},
                "B": {"inputs": [], "settle_ms": 4294967295},
            },
        })
        status = wait_applied(revision)
        assert all(status["amplifiers"][name]["state"] == "disabled" for name in ("A", "B"))
        saved = get("/api/config")
        assert saved["amplifiers"]["A"]["settle_ms"] == 0
        assert saved["amplifiers"]["B"]["settle_ms"] == 4294967295
        print("PASS: disabled inputs and full uint32 settling range", flush=True)

        inputs = [{"channel": "A", "gain": 64}, {"channel": "B", "gain": 32}]
        revision = patch({
            "sample_interval_ms": 10,
            "amplifiers": {
                "A": {"inputs": inputs, "settle_ms": 400},
                "B": {"inputs": inputs, "settle_ms": 400},
            },
        })
        wait_applied(revision)
        observed: set[str] = set()
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            status = get("/api/status")
            for name in ("A", "B"):
                sample = status["amplifiers"][name]["last_sample"]
                if sample and sample["config_revision"] == revision:
                    assert -8388608 <= sample["raw"] <= 8388607
                    assert sample["input"] == name + ("1" if sample["channel"] == "A" else "2")
                    assert sample["gain"] == (64 if sample["channel"] == "A" else 32)
                    observed.add(sample["input"])
            if observed == {"A1", "A2", "B1", "B2"}:
                break
            time.sleep(0.05)
        assert observed == {"A1", "A2", "B1", "B2"}, observed
        print("PASS: all four physical inputs alternate with correct labels and gains", flush=True)

        revision = patch({
            "amplifiers": {
                "A": {"inputs": [{"channel": "B", "gain": 32}], "settle_ms": 3000},
                "B": {"inputs": [{"channel": "A", "gain": 128}], "settle_ms": 0},
            },
        })
        deadline = time.monotonic() + 10
        independent = False
        while time.monotonic() < deadline:
            status = get("/api/status")
            sample = status["amplifiers"]["B"]["last_sample"]
            if (
                status["active_revision"] == revision
                and status["amplifiers"]["A"]["state"] == "settling"
                and sample
                and sample["config_revision"] == revision
            ):
                assert sample["input"] == "B1" and sample["gain"] == 128
                independent = True
                break
            time.sleep(0.05)
        assert independent, status
        status = wait_applied(revision)
        sample = status["amplifiers"]["A"]["last_sample"]
        assert sample["input"] == "A2" and sample["gain"] == 32
        print("PASS: zero delay and independent acquisition while the other amplifier settles", flush=True)
    finally:
        restored_revision = patch(baseline)
        assert get("/api/config") == baseline
        # A saved experiment can intentionally have a multi-day settling delay.
        if all(amplifier["settle_ms"] <= 3000 for amplifier in baseline["amplifiers"].values()):
            wait_applied(restored_revision)
        print("RESTORED: original saved configuration", flush=True)

    if args.csv_port is not None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect((urlsplit(origin).hostname, 88))
            local_host = route.getsockname()[0]
        observed_inputs: set[str] = set()

        def received() -> dict:
            with urlopen(f"http://127.0.0.1:{args.csv_port}/v1/csv", timeout=15) as response:
                return json.load(response)

        initial = received()
        assert initial["available"]
        try:
            inputs = [{"channel": "A", "gain": 64}, {"channel": "B", "gain": 32}]
            patch({
                "sample_interval_ms": 100,
                "amplifiers": {
                    "A": {"inputs": inputs, "settle_ms": 400},
                    "B": {"inputs": inputs, "settle_ms": 400},
                },
                "csv": {"destination": f"http://{local_host}:{args.csv_port}/v1/csv"},
            })
            deadline = time.monotonic() + 150
            while time.monotonic() < deadline:
                delivery = received()
                for row in delivery["recent"]:
                    values = row["values"]
                    label = values["input"]
                    assert row["source_sequence"] == values["rownum"]
                    assert row["received_time_ns"] > 0
                    assert label in {"A1", "A2", "B1", "B2"}
                    assert values["gain"] in ({64, 128} if label.endswith("1") else {32})
                    assert -8388608 <= values["raw"] <= 8388607
                    timestamp_us = values["device_time_unix_us"]
                    utc = datetime.fromtimestamp(timestamp_us // 1_000_000, UTC)
                    expected = (utc + timedelta(hours=1)).strftime("%H:%M:%S")
                    expected += f".{timestamp_us // 1000 % 1000:03d}"
                    assert values["device_time"] == expected, row
                    observed_inputs.add(label)
                if observed_inputs == {"A1", "A2", "B1", "B2"}:
                    break
                time.sleep(0.5)
            assert observed_inputs == {"A1", "A2", "B1", "B2"}, delivery
            delivery_rows = delivery["rows_received"] - initial["rows_received"]
            assert delivery_rows >= 300
            if args.log_dir:
                args.log_dir.mkdir(parents=True, exist_ok=True)
                (args.log_dir / "csv_delivery.json").write_text(json.dumps(delivery, indent=2))
            print(f"PASS: actual LinkHub CSV delivery ({delivery_rows} rows, all four inputs)", flush=True)
            before_rotation = get("/api/status")["csv"]["filename"]
            code, rotated = request("/api/csv/rotate", "POST")
            assert code == 200 and rotated["filename"] != before_rotation, (code, rotated)
            print("PASS: explicit CSV rotation and partial-batch flush", flush=True)

            if args.serial_port:
                saved = get("/api/config")
                with serial.Serial(port=None, baudrate=115200, timeout=0.25) as console:
                    console.port = args.serial_port
                    console.dtr = False
                    console.rts = False
                    console.open()
                    console.rts = True
                    time.sleep(0.1)
                    console.rts = False
                    boot = bytearray()
                    deadline = time.monotonic() + 15
                    while time.monotonic() < deadline:
                        boot.extend(console.read(4096))
                        if b"Wi-Fi connected:" in boot:
                            break
                text = boot.decode(errors="replace")
                if args.log_dir:
                    args.log_dir.mkdir(parents=True, exist_ok=True)
                    (args.log_dir / "boot.log").write_text(text, encoding="utf-8")
                assert "RAWES loadcell started" in text, text
                assert "Wi-Fi connected:" in text, text
                assert "Guru Meditation" not in text and "abort()" not in text, text
                assert get("/api/config") == saved
                assert get("/api/status")["requested_revision"] == 1
                wait_applied(1)
                print("PASS: USB reboot, clean boot, Wi-Fi reconnect and NVS persistence", flush=True)
        finally:
            restored_revision = patch(baseline)
            assert get("/api/config") == baseline
            if all(amplifier["settle_ms"] <= 3000 for amplifier in baseline["amplifiers"].values()):
                wait_applied(restored_revision)
            print("RESTORED: original configuration after delivery/reboot checks", flush=True)

    deadline = time.monotonic() + 90
    while True:
        clock = get("/time")
        if clock["ntp_synchronized"]:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError(f"SNTP did not synchronize: {clock}")
        time.sleep(1)
    comparisons = []
    for _ in range(10):
        started = time.time_ns()
        clock = get("/time")
        ended = time.time_ns()
        assert clock["ntp_synchronized"] and clock["last_sync_age_ms"] >= 0
        comparisons.append({
            "round_trip_ms": (ended - started) / 1e6,
            "esp_minus_host_ms": (clock["unix_time_us"] * 1000 - (started + ended) // 2) / 1e6,
        })
        time.sleep(0.05)
    best = min(comparisons, key=lambda sample: sample["round_trip_ms"])
    best["approx_network_uncertainty_ms"] = best["round_trip_ms"] / 2
    if args.log_dir:
        args.log_dir.mkdir(parents=True, exist_ok=True)
        (args.log_dir / "clock_comparison.json").write_text(json.dumps(best, indent=2))
    print("CLOCK: " + json.dumps(best), flush=True)
    print("PASS: live configuration, acquisition, and synchronized clock checks", flush=True)


if __name__ == "__main__":
    main()
