"""HERO3 mock HTTP acceptance tests: no cameras or real credentials."""

from collections.abc import Iterator
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import StringIO
import json
from pathlib import Path
import socket
import subprocess
import sys
from threading import Thread
from typing import Any
from urllib.parse import parse_qs, unquote_to_bytes, urlsplit
from uuid import uuid4

import pytest

from groundstation import gopro
from groundstation.gopro import CameraError, Hero3Camera, RecordingJob, main


OLD = "/videos/DCIM/100GOPRO/GOPR0001.MP4"
NEW = "/videos/DCIM/100GOPRO/GOPR0002.MP4"
CHAPTER = "/videos/DCIM/100GOPRO/GP010002.MP4"
TOKEN = "mock token?&private"


class MockCamera:
    def __init__(self) -> None:
        self.recording = False
        self.start_works = True
        self.disconnect_start = False
        self.disconnect_switch = False
        self.stop_delay = 0
        self.finalize_delay = 0
        self.stop_requested = False
        self.requests: list[str] = []
        self.files = {OLD: b"old-video"}
        self.new_files = {NEW: b"new-video", CHAPTER: b"chapter"}
        self.settings = [2, 3]
        self.mode = 0
        self.remaining = 100
        self.profiles = b"\x00"
        self.bad_readback = False
        self.bad_status = False
        self.reject = False
        self.truncate = False
        self.length = True
        self.redirect = False
        self.host = ""
        self.wifi_mode = 1

    def response(self, request: str) -> tuple[int, bytes, dict[str, str]]:
        self.requests.append(request)
        url = urlsplit(request)
        query = parse_qs(url.query)
        payload = unquote_to_bytes(url.query.split("&p=", 1)[1]) if "&p=" in url.query else b""
        if url.path.startswith(("/camera/", "/bacpac/")):
            assert query["t"] == [TOKEN]
            if self.reject:
                return 200, b"\x01", {}
            match url.path:
                case "/camera/sx":
                    if self.bad_status:
                        return 200, b"\x00\x01", {}
                    if self.stop_requested:
                        if self.stop_delay:
                            self.stop_delay -= 1
                        else:
                            self.recording = False
                    body = bytearray(52)
                    body[1] = self.mode
                    body[25:27] = self.remaining.to_bytes(2)
                    body[29] = int(self.recording)
                    body[50:52] = bytes(self.settings)
                    return 200, bytes(body), {}
                case "/camera/CM":
                    self.mode = payload[0]
                case "/camera/VV":
                    self.settings[0] = payload[0]
                case "/camera/FS":
                    self.settings[1] = payload[0]
                case "/bacpac/SH":
                    if payload == b"\x01":
                        self.recording = self.start_works
                        if self.disconnect_start:
                            raise ConnectionResetError
                    else:
                        self.stop_requested = True
                case "/bacpac/wi":
                    return 200, bytes([0, self.wifi_mode]), {}
                case "/bacpac/ws":
                    return 200, self.profiles, {}
                case "/bacpac/WS":
                    self.profiles = b"\x00" + payload + b"\x00"
                    if self.bad_readback:
                        self.profiles += b"bad"
                case "/bacpac/WI":
                    self.wifi_mode = 5
                    if self.disconnect_switch:
                        raise ConnectionResetError
                    return 200, b"\x00\x05", {}
            return 200, b"\x00", {}
        if url.path == "/videos/DCIM/":
            body = (
                '<a href="100GOPRO/">dir</a><a href="http://evil.invalid/videos/DCIM/999GOPRO/">evil</a>'
                '<a href="../escape/">escape</a><a href="100GOPRO%2f/">encoded</a>'
            )
            return 200, body.encode(), {}
        if url.path == "/videos/DCIM/100GOPRO/":
            if self.stop_requested and not self.recording:
                if self.finalize_delay:
                    self.finalize_delay -= 1
                else:
                    self.files.update(self.new_files)
            body = "".join(f'<a href="{Path(name).name}">clip</a>' for name in self.files)
            body += (
                '<a href="/live/amba.mp4">live</a><a href="movie.LRV">low</a>'
                '<a href="../../escape.MP4">escape</a><a href="https://evil.invalid/file.MP4">evil</a>'
                '<a href="GOPR0003.MP4?t=secret">query</a><a href="%2e%2e/evil.MP4">encoded</a>'
            )
            return 200, body.encode(), {}
        if url.path in self.files:
            if self.redirect:
                return 302, b"", {"Location": "http://evil.invalid/?private"}
            body = self.files[url.path]
            headers: dict[str, str] = {}
            if self.length:
                headers["Content-Length"] = str(len(body) + (100 if self.truncate else 0))
            return 200, body, headers
        return 404, b"missing", {}


@contextmanager
def serve(mock: MockCamera) -> Iterator[Hero3Camera]:
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            try:
                code, body, headers = mock.response(self.path)
            except ConnectionResetError:
                self.connection.shutdown(socket.SHUT_RDWR)
                self.connection.close()
                return
            self.send_response(code)
            for key, value in headers.items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: Any) -> None:
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
    thread.start()
    port = server.server_port
    mock.host = f"127.0.0.1:{port}"
    try:
        yield Hero3Camera(mock.host, TOKEN, media_port=port, timeout=1)
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


@pytest.fixture
def rig(tmp_path: Path) -> Iterator[tuple[MockCamera, RecordingJob, list[dict[str, Any]]]]:
    mock = MockCamera()
    events: list[dict[str, Any]] = []
    with serve(mock) as camera:
        job = RecordingJob(
            camera, tmp_path, str(uuid4()), events.append,
            poll_interval=0.005, deadline=0.15, settle=0,
        )
        yield mock, job, events


def test_record_stop_chapters_fetch_and_retry(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, events = rig
    mock.stop_delay, mock.finalize_delay = 2, 2
    job.start()
    assert job.data["state"] == "recording"
    assert job.data["baseline"] == [OLD]
    job.start()  # Confirmed repeat joins the owned recording, no shutter repeat.
    job.stop()
    job.stop()
    assert job.data["sources"] == sorted([CHAPTER, NEW])
    assert not job.data["cleanup_needed"]
    job.fetch()
    requests = len(mock.requests)
    job.fetch()
    assert len(mock.requests) == requests
    assert len(job.data["files"]) == 2
    assert all(f["transfer_verified"] and not f["media_verified"] for f in job.data["files"])
    assert not any(f["source"] == OLD for f in job.data["files"])
    assert events[-1]["received_bytes"] > 0
    assert all((job.directory / f["path"]).read_bytes() == mock.files[f["source"]] for f in job.data["files"])
    starts = [p for p in mock.requests if "/bacpac/SH" in p and "p=%01" in p]
    assert len(starts) == 1
    assert TOKEN not in job.manifest_path.read_text()


@pytest.mark.parametrize("disconnect", [False, True])
def test_start_200_without_recording_never_retried(
    rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]], disconnect: bool,
) -> None:
    mock, job, _ = rig
    mock.start_works, mock.disconnect_start = False, disconnect
    with pytest.raises(CameraError, match="cleanup"):
        job.start()
    assert job.data["state"] == "start_attempted" and job.data["cleanup_needed"]
    with pytest.raises(CameraError, match="never repeat"):
        job.start()
    assert sum("/bacpac/SH" in p and "p=%01" in p for p in mock.requests) == 1
    with pytest.raises(CameraError, match="not finalized"):
        job.stop()
    assert not job.data["cleanup_needed"]
    assert job.data["state"] == "stop_pending"


def test_lost_start_response_reconciles_without_resending(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, _ = rig
    mock.disconnect_start = True
    job.start()
    assert job.data["state"] == "recording"
    assert sum("/bacpac/SH" in p for p in mock.requests) == 1


def test_refuse_preexisting_capture(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, _ = rig
    mock.recording = True
    with pytest.raises(CameraError, match="ownership"):
        job.start()
    assert not job.manifest_path.exists()
    assert not any("/bacpac/SH" in p for p in mock.requests)


@pytest.mark.parametrize("change", ["experiment", "host"])
def test_manifest_ownership_prevents_stopping(
    rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]], change: str,
) -> None:
    mock, job, _ = rig
    job.start()
    if change == "experiment":
        job.experiment_id = str(uuid4())
    else:
        job.camera.control_origin = "http://127.0.0.2"
    with pytest.raises(CameraError, match="ownership"):
        job.stop()
    assert mock.recording


def test_preset_settings_verified_and_restored(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, _ = rig
    job.preset = "720p120"
    job.start()
    assert mock.settings == [1, 9]
    job.stop()
    assert mock.settings == [2, 3]
    assert job.data["settings_restored"]


@pytest.mark.parametrize("remaining,bad_status,reject", [(0, False, False), (10, True, False), (10, False, True)])
def test_preflight_invalid_status_or_full_sd_refuses_start(
    rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]], remaining: int, bad_status: bool, reject: bool,
) -> None:
    mock, job, _ = rig
    mock.remaining, mock.bad_status, mock.reject = remaining, bad_status, reject
    with pytest.raises(CameraError):
        job.start()
    assert not any("/bacpac/SH" in p for p in mock.requests)


def test_truncated_transfer_preserves_source_set_and_retries(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, _ = rig
    job.start()
    job.stop()
    mock.truncate = True
    with pytest.raises(CameraError, match="truncated|interrupted"):
        job.fetch()
    assert not list(job.directory.glob("*.MP4"))
    assert not list(job.directory.glob("*.partial"))
    mock.truncate = False
    mock.files["/videos/DCIM/100GOPRO/GOPR9999.MP4"] = b"unrelated"
    job.fetch()
    assert len(job.data["files"]) == 2
    assert job.data["sources"] == sorted([CHAPTER, NEW])


def test_collision_preserves_existing_file(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    _, job, _ = rig
    job.start()
    job.stop()
    path = job.directory / "gopro-100GOPRO-GP010002.MP4"
    path.write_bytes(b"must-not-overwrite")
    with pytest.raises(CameraError, match="collision"):
        job.fetch()
    assert path.read_bytes() == b"must-not-overwrite"


def test_publish_race_does_not_clobber(
    rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]], monkeypatch: pytest.MonkeyPatch,
) -> None:
    _, job, _ = rig
    job.start()
    job.stop()
    original = job.camera.download

    def raced(source: str, target: Path, progress: Any) -> int:
        size = original(source, target, progress)
        (job.directory / "gopro-100GOPRO-GOPR0002.MP4").write_bytes(b"racer")
        return size

    monkeypatch.setattr(job.camera, "download", raced)
    with pytest.raises(FileExistsError):
        job.fetch()
    assert (job.directory / "gopro-100GOPRO-GOPR0002.MP4").read_bytes() == b"racer"
    assert not list(job.directory.glob("*.partial"))


def test_retry_recovers_publication_interrupted_before_manifest_commit(
    rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]], monkeypatch: pytest.MonkeyPatch,
) -> None:
    mock, job, _ = rig
    job.start()
    job.stop()
    original = job.save

    def interrupted() -> None:
        if job.data["files"]:
            raise OSError("simulated worker interruption")
        original()

    monkeypatch.setattr(job, "save", interrupted)
    with pytest.raises(OSError):
        job.fetch()
    assert len(list(job.directory.glob("*.MP4"))) == 1
    monkeypatch.setattr(job, "save", original)
    before = len(mock.requests)
    job.fetch()
    copies = [p for p in mock.requests[before:] if p.endswith(".MP4")]
    assert len(copies) == 1
    assert len(job.data["files"]) == 2
    assert "pending_publication" not in job.data


def test_directory_filter_and_redirect_protection(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, _ = rig
    assert job.camera.media() == [OLD]
    mock.redirect = True
    with pytest.raises(CameraError, match="status 302"):
        job.camera.download(OLD, job.directory / "download.partial", lambda *_: None)
    assert not any("evil.invalid" in path for path in mock.requests)


def test_fetch_without_stop_refused(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    _, job, _ = rig
    job.start()
    with pytest.raises(CameraError, match="Stop"):
        job.fetch()


def test_multiple_distinct_captures_are_not_silently_adopted(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, _ = rig
    job.start()
    mock.new_files["/videos/DCIM/100GOPRO/GOPR0003.MP4"] = b"unrelated"
    with pytest.raises(CameraError, match="Ambiguous"):
        job.stop()
    assert job.data["sources"] == []
    assert not job.data["cleanup_needed"]


def test_no_content_length_still_verifies_nonempty(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    mock, job, events = rig
    job.start()
    job.stop()
    mock.length = False
    job.fetch()
    assert all("total_bytes" not in event for event in events)


def test_wifi_encoding_and_connection_loss_not_success() -> None:
    mock = MockCamera()
    mock.disconnect_switch = True
    with serve(mock) as camera, pytest.raises(CameraError, match="unconfirmed"):
        camera.configure_wifi("test &SSID", "mock&key+")
    payload = b"\x01\x04\x09mock&key+\x0atest &SSID"
    request = next(p for p in mock.requests if "/bacpac/WS?" in p)
    assert request.endswith("&p=" + "".join(f"%{byte:02x}" for byte in payload))
    assert "%25" not in request
    assert sum("/bacpac/WI?" in p for p in mock.requests) == 1


def test_wifi_preserves_existing_profiles() -> None:
    mock = MockCamera()
    old = b"\x04\x08old-key!\x03old"
    mock.profiles = b"\x00\x01" + old + b"\x00"
    with serve(mock) as camera, pytest.raises(CameraError, match="unverified"):
        camera.configure_wifi("new", "new-key!")
    assert mock.profiles == b"\x00\x02" + old + b"\x04\x08new-key!\x03new\x00"
    assert next(p for p in mock.requests if "/bacpac/WI?" in p).endswith("p=%05%01")


@pytest.mark.parametrize("profiles", [b"\x00\x01bad\x00", b"\x00\x06\x00", b"\x00\x01\x02\x08password\x03old\x00"])
def test_wifi_malformed_profiles_require_explicit_replacement(profiles: bytes) -> None:
    mock = MockCamera()
    mock.profiles = profiles
    with serve(mock) as camera:
        with pytest.raises(CameraError, match="preserve"):
            camera.configure_wifi("new", "new-key!")
        assert not any("/bacpac/WS?" in p for p in mock.requests)
        with pytest.raises(CameraError, match="unverified"):
            camera.configure_wifi("new", "new-key!", replace=True)
    assert mock.profiles == b"\x00\x01\x04\x08new-key!\x03new\x00"


def test_wifi_readback_failure_prevents_switch() -> None:
    mock = MockCamera()
    mock.bad_readback = True
    with serve(mock) as camera, pytest.raises(CameraError, match="readback"):
        camera.configure_wifi("new", "new-key!")
    assert not any("/bacpac/WI?" in p for p in mock.requests)


def test_wifi_target_readback_confirms_association(monkeypatch: pytest.MonkeyPatch) -> None:
    mock = MockCamera()
    with serve(mock) as camera:
        def target(host: str, token: str, *, timeout: float) -> Hero3Camera:
            return Hero3Camera(host, token, timeout=timeout, media_port=int(mock.host.split(":")[1]))

        monkeypatch.setattr(gopro, "Hero3Camera", target)
        camera.configure_wifi("new", "new-key!", target_host=mock.host)
    assert mock.wifi_mode == 5
    assert any(p == "/videos/DCIM/" for p in mock.requests)


def test_cli_status_complete_jsonl(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    mock = MockCamera()
    with serve(mock) as camera:
        monkeypatch.setattr(gopro, "Hero3Camera", lambda *_: camera)
        monkeypatch.setattr("sys.stdin", StringIO(json.dumps({"host": mock.host, "token": TOKEN})))
        assert main(["status", "--worker"]) == 0
    events = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert events == [
        {"state": "running", "phase": "status"},
        {"state": "complete", "phase": "idle", "recording": False},
    ]


def test_wifi_refuses_while_recording() -> None:
    mock = MockCamera()
    mock.recording = True
    with serve(mock) as camera, pytest.raises(CameraError, match="while recording"):
        camera.configure_wifi("new", "new-key!")
    assert not any("/bacpac/WS?" in p for p in mock.requests)


def test_cli_sanitizes_errors_and_rejects_models(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    monkeypatch.setenv("HTTP_PROXY", "http://evil.invalid")
    config = {"host": "127.0.0.1:1", "token": TOKEN, "model": "hero3"}
    monkeypatch.setattr("sys.stdin", StringIO(json.dumps(config)))
    assert main(["status", "--worker"]) == 1
    output = capsys.readouterr().out
    assert TOKEN not in output and "?t=" not in output and "evil.invalid" not in output
    assert json.loads(output.splitlines()[-1])["state"] == "failed"
    config["model"] = "hero12"
    monkeypatch.setattr("sys.stdin", StringIO(json.dumps(config)))
    assert main(["status", "--worker"]) == 1
    assert "Unsupported camera model" in capsys.readouterr().out


def test_standalone_reads_local_general_yaml(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str],
) -> None:
    mock = MockCamera()
    config = tmp_path / "linkhub.yaml"
    config.write_text(f"gopro:\n  enabled: true\n  model: hero3\n  host: '{mock.host}'\n  token: 'mock-token'\n")
    with serve(mock) as camera:
        monkeypatch.setattr(gopro, "Hero3Camera", lambda *_: camera)
        assert main(["status", "--config", str(config)]) == 0
    assert json.loads(capsys.readouterr().out.splitlines()[-1])["state"] == "complete"


def test_standalone_wifi_prompts_without_experiment_arguments(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str],
) -> None:
    config = tmp_path / "linkhub.yaml"
    config.write_text("gopro:\n  enabled: true\n  host: '127.0.0.1'\n  token: 'mock-token'\n")
    camera = Hero3Camera("127.0.0.1", "mock-token")
    credentials = iter(["mock SSID", "mock-key"])
    calls: list[tuple[str, str, bool, str | None]] = []

    def configure(ssid: str, passphrase: str, *, replace: bool, target_host: str | None) -> None:
        calls.append((ssid, passphrase, replace, target_host))

    monkeypatch.setattr(gopro, "Hero3Camera", lambda *_: camera)
    monkeypatch.setattr(camera, "configure_wifi", configure)
    monkeypatch.setattr("sys.stdin.isatty", lambda: True)
    monkeypatch.setattr(gopro.getpass, "getpass", lambda _: next(credentials))
    assert main(["configure-wifi", "--config", str(config)]) == 0
    assert calls == [("mock SSID", "mock-key", False, None)]
    output = capsys.readouterr().out
    assert "mock-key" not in output and "mock SSID" not in output
    assert json.loads(output.splitlines()[-1]) == {"state": "complete", "phase": "wifi_verified"}


def test_standalone_refuses_explicitly_disabled_camera(
    tmp_path: Path, capsys: pytest.CaptureFixture[str],
) -> None:
    config = tmp_path / "linkhub.yaml"
    config.write_text("gopro:\n  enabled: false\n  host: '127.0.0.1'\n  token: 'mock-token'\n")
    assert main(["status", "--config", str(config)]) == 1
    event = json.loads(capsys.readouterr().out)
    assert event["state"] == "failed"
    assert "disabled" in event["error"]


@pytest.mark.parametrize(
    "text", ["{bad mock-token", '{"host":"127.0.0.1","token":123}', "[]", "x" * 65537],
    ids=["malformed", "bad-token-type", "non-object", "oversized"],
)
def test_worker_configuration_errors_are_sanitized(
    text: str, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.setattr("sys.stdin", StringIO(text))
    assert main(["status", "--worker"]) == 1
    output = capsys.readouterr().out
    assert "mock-token" not in output
    assert json.loads(output)["state"] == "failed"


def test_worker_lock_prevents_concurrent_jobs(rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]]) -> None:
    _, job, _ = rig
    with job.locked(), pytest.raises(CameraError, match="already running"), job.locked():
        pytest.fail("Lock admitted concurrent worker")
    with job.locked():
        pass


def test_terminated_worker_releases_lock_for_retry(
    rig: tuple[MockCamera, RecordingJob, list[dict[str, Any]]],
) -> None:
    _, job, _ = rig
    script = (
        "import sys,time; from pathlib import Path; "
        "from groundstation.gopro import Hero3Camera,RecordingJob; "
        "j=RecordingJob(Hero3Camera('127.0.0.1','mock'),Path(sys.argv[1]),sys.argv[2],lambda _:None); "
        "lock=j.locked(); lock.__enter__(); print('ready',flush=True); time.sleep(60)"
    )
    worker = subprocess.Popen(
        [sys.executable, "-c", script, str(job.directory), job.experiment_id],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        assert worker.stdout is not None
        assert worker.stdout.readline().strip() == "ready"
        with pytest.raises(CameraError, match="already running"), job.locked():
            pytest.fail("Live worker lock was ignored")
    finally:
        worker.kill()
        worker.communicate(timeout=5)
    with job.locked():
        pass
