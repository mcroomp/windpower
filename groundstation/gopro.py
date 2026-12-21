"""Host-side HERO3 recording jobs. Credentials use local YAML or worker stdin.

Run ``uv run python -m groundstation.gopro --help`` for the JSON Lines CLI.
Transfers verify bytes, not MP4 decodability; originals remain on the camera.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Generator
from contextlib import contextmanager, suppress
from dataclasses import dataclass
import getpass
import hashlib
from html.parser import HTMLParser
import http.client
import json
import os
from pathlib import Path
import re
import sys
import time
from typing import Any, Protocol, cast
from urllib.error import HTTPError, URLError
from urllib.parse import unquote, urlencode, urljoin, urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener
from uuid import UUID, uuid4

import yaml

if os.name == "nt":
    import msvcrt
else:
    import fcntl


class CameraError(Exception):
    """A deliberately credential-free error suitable for diagnostics."""

    def __init__(self, message: str, *, retryable: bool = True) -> None:
        super().__init__(message)
        self.retryable = retryable


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(
        self, req: Any, fp: Any, code: int, msg: str, headers: Any, newurl: str,
    ) -> None:
        return None


@dataclass(frozen=True)
class CameraStatus:
    recording: bool
    video_mode: bool
    progress: int
    remaining: int
    saved: int
    resolution: int
    frame_rate: int


class Camera(Protocol):
    control_origin: str
    model: str
    def status(self) -> CameraStatus: ...
    def media(self) -> list[str]: ...
    def media_ready(self, sources: list[str]) -> bool: ...
    def validate_capture(self, sources: list[str]) -> None: ...
    def video(self) -> None: ...
    def apply_preset(self, preset: str) -> None: ...
    def settings(self, resolution: int, frame_rate: int) -> None: ...
    def shutter(self, recording: bool) -> None: ...
    def download(self, source: str, target: Path, progress: Callable[[int, int | None], None]) -> int: ...


class _Links(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.links: list[str] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        if tag.lower() == "a":
            self.links.extend(value for key, value in attrs if key.lower() == "href" and value)


_MEDIA = re.compile(r"/videos/DCIM/[0-9]{3}GOPRO/[A-Za-z0-9_-]+\.MP4", re.IGNORECASE)
_DIRECTORY = re.compile(r"/videos/DCIM/[0-9]{3}GOPRO/")
_NETWORK_ERRORS = (URLError, OSError, http.client.HTTPException, TimeoutError)


class Hero3Camera:
    """The legacy HERO3 binary protocol, not a universal GoPro API."""

    model = "hero3"

    def __init__(
        self, host: str, token: str, *, media_port: int = 8080, timeout: float = 5,
    ) -> None:
        parsed = urlsplit(f"http://{host}")
        try:
            port = parsed.port
        except ValueError:
            raise CameraError("Invalid camera host", retryable=False) from None
        if (
            not parsed.hostname or parsed.username or parsed.password
            or parsed.path or parsed.query or parsed.fragment
            or not re.fullmatch(r"[A-Za-z0-9.:\[\]-]+", host)
            or not token or not 0 < timeout <= 30
        ):
            raise CameraError("Invalid camera configuration", retryable=False)
        self.control_origin = f"http://{parsed.netloc}"
        hostname = parsed.hostname
        if ":" in hostname:
            hostname = f"[{hostname}]"
        self.media_origin = f"http://{hostname}:{media_port}"
        self.token = token
        self.timeout = timeout
        self.opener = build_opener(ProxyHandler({}), _NoRedirect())
        self._control_port = port

    def _open(self, url: str) -> Any:
        try:
            response = self.opener.open(Request(url), timeout=self.timeout)
            if response.status != 200:
                response.close()
                raise CameraError("Camera returned unexpected HTTP status")
            return response
        except HTTPError as exc:
            raise CameraError(f"Camera HTTP request failed (status {exc.code})") from None
        except _NETWORK_ERRORS:
            raise CameraError("Camera connection failed or timed out") from None

    def _read(self, url: str, limit: int = 2_000_000) -> bytes:
        try:
            with self._open(url) as response:
                body = response.read(limit + 1)
            if len(body) > limit:
                raise CameraError("Camera response exceeds limit")
            return body
        except _NETWORK_ERRORS:
            raise CameraError("Camera response interrupted") from None

    def command(self, route: str, payload: bytes | None = None) -> bytes:
        query = urlencode({"t": self.token})
        if payload is not None:
            query += "&p=" + "".join(f"%{byte:02x}" for byte in payload)
        body = self._read(f"{self.control_origin}/{route}?{query}", 4096)
        if not body or body[0] != 0:
            raise CameraError("Camera rejected command or returned malformed status")
        return body

    def status(self) -> CameraStatus:
        body = self.command("camera/sx")
        if len(body) < 52 or body[29] not in (0, 1):
            raise CameraError("Malformed HERO3 status")
        return CameraStatus(
            bool(body[29]), body[1] == 0, int.from_bytes(body[13:15]),
            int.from_bytes(body[25:27]), int.from_bytes(body[27:29]),
            body[50], body[51],
        )

    def video(self) -> None:
        self.command("camera/CM", b"\x00")

    def apply_preset(self, preset: str) -> None:
        if preset != "720p120":
            raise CameraError("Unsupported HERO3 preset", retryable=False)
        self.settings(1, 9)

    def settings(self, resolution: int, frame_rate: int) -> None:
        self.command("camera/VV", bytes([resolution]))
        self.command("camera/FS", bytes([frame_rate]))
        status = self.status()
        if (status.resolution, status.frame_rate) != (resolution, frame_rate):
            raise CameraError("Camera settings readback mismatch")

    def shutter(self, recording: bool) -> None:
        self.command("bacpac/SH", bytes([int(recording)]))

    def _links(self, path: str) -> list[str]:
        parser = _Links()
        try:
            parser.feed(self._read(self.media_origin + path).decode("utf-8"))
        except (UnicodeError, ValueError):
            raise CameraError("Malformed camera directory") from None
        paths: list[str] = []
        for href in parser.links:
            try:
                parsed = urlsplit(urljoin(self.media_origin + path, href))
            except ValueError:
                continue
            if (
                f"{parsed.scheme}://{parsed.netloc}" != self.media_origin
                or parsed.query or parsed.fragment
            ):
                continue
            decoded = unquote(parsed.path)
            # Decoding must not introduce separators or ambiguous encodings.
            if decoded != parsed.path or "\\" in decoded:
                continue
            if _DIRECTORY.fullmatch(decoded) or _MEDIA.fullmatch(decoded):
                paths.append(decoded)
        return paths

    def media(self) -> list[str]:
        result: set[str] = set()
        directories = self._links("/videos/DCIM/")
        for directory in sorted(set(directories)):
            if not _DIRECTORY.fullmatch(directory):
                continue
            for path in self._links(directory):
                if _MEDIA.fullmatch(path) and path.startswith(directory):
                    result.add(path)
        return sorted(result)

    def media_ready(self, sources: list[str]) -> bool:
        for source in sources:
            if not _MEDIA.fullmatch(source):
                raise CameraError("Invalid media source", retryable=False)
            try:
                with self._open(self.media_origin + source) as response:
                    if not response.read(1):
                        return False
            except (CameraError, *_NETWORK_ERRORS):
                return False
        return True

    def validate_capture(self, sources: list[str]) -> None:
        captures: set[str] = set()
        for source in sources:
            match = re.fullmatch(r"(?:GOPR|GP[0-9]{2})([0-9]{4})\.MP4", source.rsplit("/", 1)[-1], re.IGNORECASE)
            if match is None:
                raise CameraError("Ambiguous camera media; unrecognized HERO3 original name", retryable=False)
            captures.add(match[1])
        if len(captures) != 1:
            raise CameraError("Ambiguous camera media; multiple captures appeared", retryable=False)

    def download(
        self, source: str, target: Path, progress: Callable[[int, int | None], None],
    ) -> int:
        if not _MEDIA.fullmatch(source):
            raise CameraError("Invalid media source", retryable=False)
        received = 0
        try:
            with self._open(self.media_origin + source) as response, target.open("xb") as output:
                header = response.headers.get("Content-Length")
                try:
                    total = int(header) if header is not None else None
                except ValueError:
                    raise CameraError("Invalid media length") from None
                if total is not None and total <= 0:
                    raise CameraError("Empty camera media")
                deadline = time.monotonic() + 1800
                while True:
                    if time.monotonic() >= deadline:
                        raise CameraError("Media transfer deadline exceeded")
                    block = response.read1(256 * 1024)
                    if not block:
                        break
                    output.write(block)
                    received += len(block)
                    progress(received, total)
                output.flush()
                os.fsync(output.fileno())
            if not received or (total is not None and received != total):
                raise CameraError("Media transfer was empty or truncated")
            return received
        except _NETWORK_ERRORS:
            raise CameraError("Media transfer interrupted") from None

    def configure_wifi(
        self, ssid: str, passphrase: str, *, replace: bool = False,
        target_host: str | None = None,
    ) -> None:
        if self.status().recording:
            raise CameraError("Refusing Wi-Fi changes while recording", retryable=False)
        mode = self.command("bacpac/wi")
        if len(mode) != 2 or mode[1] not in (1, 5):
            raise CameraError("Unexpected Wi-Fi mode")
        key, name = passphrase.encode("utf-8"), ssid.encode("utf-8")
        if not 8 <= len(key) <= 32 or not 1 <= len(name) <= 32:
            raise CameraError("Invalid WPA2 key or SSID byte length", retryable=False)
        existing = self.command("bacpac/ws")
        records: list[bytes] = []
        if existing != b"\x00" and not replace:
            if len(existing) < 3 or existing[-1] != 0 or existing[1] > 5:
                raise CameraError("Cannot preserve malformed Wi-Fi profiles", retryable=False)
            offset = 2
            for _ in range(existing[1]):
                start = offset
                if offset + 2 > len(existing) - 1 or existing[offset] != 4:
                    raise CameraError("Cannot preserve unsupported Wi-Fi profiles", retryable=False)
                key_length = existing[offset + 1]
                offset += 2 + key_length
                if not 8 <= key_length <= 32 or offset >= len(existing) - 1:
                    raise CameraError("Cannot preserve malformed Wi-Fi profiles", retryable=False)
                name_length = existing[offset]
                offset += 1 + name_length
                if not 1 <= name_length <= 32 or offset > len(existing) - 1:
                    raise CameraError("Cannot preserve malformed Wi-Fi profiles", retryable=False)
                records.append(existing[start:offset])
            if offset != len(existing) - 1:
                raise CameraError("Cannot preserve malformed Wi-Fi profiles", retryable=False)
        record = b"\x04" + bytes([len(key)]) + key + bytes([len(name)]) + name
        if record in records:
            index = records.index(record)
        else:
            if len(records) >= 5:
                raise CameraError("Wi-Fi profile list is full; explicit replacement required", retryable=False)
            index = len(records)
            records.append(record)
        payload = bytes([len(records)]) + b"".join(records)
        self.command("bacpac/WS", payload)
        if self.command("bacpac/ws") != b"\x00" + payload + b"\x00":
            raise CameraError("Wi-Fi profile readback mismatch")
        try:
            switched = self.command("bacpac/WI", bytes([5, index]))
            if switched != b"\x00\x05":
                raise CameraError("Wi-Fi switch acknowledgement invalid")
        except CameraError:
            # A switch can tear down the hotspot before its reply is delivered.
            if not target_host:
                raise CameraError("Wi-Fi switch unconfirmed; verify the reserved camera address") from None
        if not target_host:
            raise CameraError("Wi-Fi association unverified; configure a reserved target host")
        target = Hero3Camera(target_host, self.token, timeout=self.timeout)
        if target.command("bacpac/wi") != b"\x00\x05":
            raise CameraError("Target camera Wi-Fi association unverified")
        target.status()
        target.media()


class RecordingJob:
    """Persistent ownership and artifact operations, independent of camera codes."""

    def __init__(
        self, camera: Camera, directory: Path, experiment_id: str,
        emit: Callable[[dict[str, Any]], None], *, preset: str | None = None,
        poll_interval: float = 0.5, deadline: float = 20, settle: float = 2,
    ) -> None:
        try:
            self.experiment_id = str(UUID(experiment_id))
        except ValueError:
            raise CameraError("Invalid experiment ID", retryable=False) from None
        if not directory.is_dir() or directory.is_symlink():
            raise CameraError("Experiment directory must already exist", retryable=False)
        if preset not in (None, "720p120"):
            raise CameraError("Unsupported HERO3 preset", retryable=False)
        self.directory = directory.resolve()
        self.manifest_path = self.directory / "gopro.json"
        self.camera, self.emit, self.preset = camera, emit, preset
        self.poll_interval, self.deadline, self.settle = poll_interval, deadline, settle
        self.data: dict[str, Any] = {}

    @contextmanager
    def locked(self) -> Generator[None]:
        lock = self.directory / ".gopro.lock"
        if lock.is_symlink():
            raise CameraError("Invalid camera job lock", retryable=False)
        # OS locks release on worker termination; do not unlink a lock inode that
        # another worker may already have opened.
        with lock.open("a+b") as output:
            output.seek(0, os.SEEK_END)
            if not output.tell():
                output.write(b"\x00")
                output.flush()
            output.seek(0)
            try:
                if os.name == "nt":
                    msvcrt.locking(output.fileno(), msvcrt.LK_NBLCK, 1)
                else:
                    fcntl.flock(output.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                raise CameraError("Camera job already running") from None
            try:
                yield
            finally:
                output.seek(0)
                if os.name == "nt":
                    msvcrt.locking(output.fileno(), msvcrt.LK_UNLCK, 1)
                else:
                    fcntl.flock(output.fileno(), fcntl.LOCK_UN)

    def load(self) -> None:
        try:
            if self.manifest_path.is_symlink():
                raise CameraError("Invalid camera manifest", retryable=False)
            raw: Any = json.loads(self.manifest_path.read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                raise CameraError("Invalid camera manifest", retryable=False)
            data = cast(dict[str, Any], raw)
            if (
                data.get("version") != 1
                or data.get("experiment_id") != self.experiment_id
                or data.get("model") != self.camera.model
                or data.get("camera_origin") != self.camera.control_origin
                or not isinstance(data.get("baseline"), list)
                or not isinstance(data.get("sources"), list)
                or not isinstance(data.get("files"), list)
                or not all(isinstance(p, str) and _MEDIA.fullmatch(p) for p in cast(list[Any], data["baseline"] + data["sources"]))
                or not all(isinstance(f, dict) for f in cast(list[Any], data["files"]))
                or data.get("state") not in ("prepared", "start_attempted", "recording", "stop_pending", "idle", "fetching", "transferred")
                or not isinstance(data.get("original_settings"), list)
                or len(data["original_settings"]) != 2
                or not all(type(v) is int and 0 <= v <= 255 for v in cast(list[Any], data["original_settings"]))
            ):
                raise CameraError("Camera manifest ownership or schema mismatch", retryable=False)
            self.data = data
        except (OSError, ValueError, TypeError):
            raise CameraError("Camera manifest unavailable or invalid", retryable=False) from None

    def save(self) -> None:
        temporary = self.directory / f".gopro-{uuid4().hex}.partial"
        try:
            with temporary.open("x", encoding="utf-8") as output:
                json.dump(self.data, output, indent=2)
                output.write("\n")
                output.flush()
                os.fsync(output.fileno())
            if self.manifest_path.is_symlink():
                raise CameraError("Invalid camera manifest", retryable=False)
            os.replace(temporary, self.manifest_path)
        finally:
            temporary.unlink(missing_ok=True)

    def _wait(self, predicate: Callable[[], bool], message: str) -> None:
        end = time.monotonic() + self.deadline
        while True:
            if predicate():
                return
            if time.monotonic() >= end:
                raise CameraError(message)
            time.sleep(self.poll_interval)

    def start(self) -> None:
        if self.manifest_path.exists() or self.manifest_path.is_symlink():
            self.load()
            if self.data["state"] == "recording" and self.camera.status().recording:
                return
            raise CameraError("Recording already attempted; reconcile with stop, never repeat Start", retryable=False)
        status = self.camera.status()
        if status.recording:
            raise CameraError("Camera is already recording; ownership unknown", retryable=False)
        if not status.remaining:
            raise CameraError("Camera has no remaining video capacity", retryable=False)
        baseline = self.camera.media()
        self.data = {
            "version": 1, "experiment_id": self.experiment_id, "model": self.camera.model,
            "camera_origin": self.camera.control_origin,
            "state": "prepared", "baseline": baseline, "sources": [], "files": [],
            "cleanup_needed": False, "preset": self.preset,
            "original_settings": [status.resolution, status.frame_rate],
        }
        self.save()
        self.camera.video()
        if self.preset:
            self.camera.apply_preset(self.preset)
        time.sleep(self.settle)
        configured = self.camera.status()
        if configured.recording or not configured.video_mode:
            raise CameraError("Video mode not verified before Start")
        self.data.update(state="start_attempted", cleanup_needed=True)
        self.save()
        # Never repeat Start: even a failed HTTP response can have side effects.
        with suppress(CameraError):
            self.camera.shutter(True)
        try:
            self._wait(lambda: self.camera.status().recording, "Start unconfirmed; owned camera cleanup needed")
        except CameraError:
            raise CameraError("Start unconfirmed; owned camera cleanup needed") from None
        self.data["state"] = "recording"
        self.save()

    def _restore(self) -> None:
        if self.data.get("preset") and not self.data.get("settings_restored"):
            settings = self.data["original_settings"]
            self.camera.settings(settings[0], settings[1])
            self.data["settings_restored"] = True
            self.save()

    def stop(self) -> None:
        self.load()
        state = self.data["state"]
        if state in ("idle", "fetching", "transferred"):
            self._restore()
            return
        if state not in ("start_attempted", "recording", "stop_pending", "prepared"):
            raise CameraError("Camera manifest has no recording ownership", retryable=False)
        status = self.camera.status()
        if state == "prepared":
            if status.recording:
                raise CameraError("Refusing to stop a recording without shutter ownership", retryable=False)
            self._restore()
            self.data.update(state="idle", cleanup_needed=False)
            self.save()
            return
        self.data["state"] = "stop_pending"
        self.save()
        if status.recording:
            with suppress(CameraError):
                self.camera.shutter(False)
        self._wait(lambda: not self.camera.status().recording, "Camera stop unconfirmed; retry owned cleanup")
        self.data["cleanup_needed"] = False
        self.save()
        self._restore()
        previous: list[str] | None = None

        def finalized() -> bool:
            nonlocal previous
            sources = sorted(set(self.camera.media()) - set(self.data["baseline"]))
            stable = bool(sources) and sources == previous
            previous = sources
            return stable and self.camera.media_ready(sources)

        self._wait(finalized, "New camera media not finalized; retry stop to reconcile")
        self.camera.validate_capture(previous or [])
        self.data.update(state="idle", sources=previous)
        self.save()

    def fetch(self) -> None:
        self.load()
        if self.data["state"] not in ("idle", "fetching", "transferred") or not self.data["sources"]:
            raise CameraError("Stop and reconcile camera media before fetching")
        self.data["state"] = "fetching"
        self.save()
        pending = self.data.get("pending_publication")
        if pending is not None:
            if not isinstance(pending, dict):
                raise CameraError("Invalid pending media publication", retryable=False)
            pending = cast(dict[str, Any], pending)
            source = pending.get("source")
            if source not in self.data["sources"] or not isinstance(source, str):
                raise CameraError("Invalid pending media ownership", retryable=False)
            relative = "gopro-" + source.removeprefix("/videos/DCIM/").replace("/", "-")
            destination = self.directory / relative
            if pending.get("path") != relative or destination.is_symlink():
                raise CameraError("Invalid pending media destination", retryable=False)
            if destination.exists():
                with destination.open("rb") as published:
                    digest = hashlib.file_digest(published, "sha256").hexdigest()
                if destination.stat().st_size != pending.get("size") or digest != pending.get("sha256"):
                    raise CameraError("Media filename collision; existing file preserved", retryable=False)
                self.data["files"].append(pending)
            del self.data["pending_publication"]
            self.save()
        for source in self.data["sources"]:
            # Include DCIM directory to avoid chapter/name collisions.
            relative = "gopro-" + source.removeprefix("/videos/DCIM/").replace("/", "-")
            destination = self.directory / relative
            existing = next((f for f in self.data["files"] if f.get("source") == source), None)
            if existing is not None:
                if (
                    existing.get("path") != relative or destination.is_symlink()
                    or not destination.is_file() or destination.stat().st_size != existing.get("size")
                ):
                    raise CameraError("Previously transferred media is missing or changed", retryable=False)
                continue
            if destination.exists() or destination.is_symlink():
                raise CameraError("Media filename collision; existing file preserved", retryable=False)
            temporary = self.directory / f".{relative}.{uuid4().hex}.partial"

            def progress(received: int, total: int | None) -> None:
                event: dict[str, Any] = {
                    "state": "running", "phase": "transferring", "received_bytes": received,
                }
                if total is not None:
                    event["total_bytes"] = total
                self.emit(event)

            try:
                size = self.camera.download(source, temporary, progress)
                with temporary.open("rb") as completed:
                    digest = hashlib.file_digest(completed, "sha256").hexdigest()
                record = {
                    "source": source, "path": relative, "size": size, "sha256": digest,
                    "transfer_verified": True, "media_verified": False,
                }
                # Persist proof before publication so a killed worker can safely
                # distinguish its published clip from an unrelated collision.
                self.data["pending_publication"] = record
                self.save()
                # Hard-link publication is atomic and refuses an existing destination.
                os.link(temporary, destination)
                self.data["files"].append(record)
                del self.data["pending_publication"]
                self.save()
            finally:
                temporary.unlink(missing_ok=True)
        self.data["state"] = "transferred"
        self.save()


def _emit(message: dict[str, Any]) -> None:
    print(json.dumps(message, separators=(",", ":")), flush=True)


def _configuration(worker: bool, path: Path | None) -> dict[str, Any]:
    try:
        if worker:
            text = sys.stdin.read(65537)
            if len(text) > 65536:
                raise CameraError("Worker configuration exceeds limit", retryable=False)
            raw: Any = json.loads(text)
        else:
            if path is None:
                raise CameraError("Use --config with local LinkHub YAML or --worker", retryable=False)
            with path.open(encoding="utf-8") as source:
                document: Any = yaml.safe_load(source)
            if not isinstance(document, dict):
                raise CameraError("Invalid local camera configuration", retryable=False)
            raw = cast(dict[str, Any], document).get("gopro")
        if not isinstance(raw, dict):
            raise CameraError("Invalid camera configuration", retryable=False)
        config = cast(dict[str, Any], raw)
        if config.get("enabled") is False:
            raise CameraError("Camera is disabled in local configuration", retryable=False)
        if not isinstance(config.get("host"), str) or not isinstance(config.get("token"), str):
            raise CameraError("Camera host and token are required", retryable=False)
        if config.get("model", "hero3") != "hero3":
            raise CameraError("Unsupported camera model", retryable=False)
        if config.get("preset") not in (None, "720p120"):
            raise CameraError("Unsupported HERO3 preset", retryable=False)
        return config
    except (OSError, ValueError, yaml.YAMLError):
        raise CameraError("Cannot read valid local camera configuration", retryable=False) from None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("status", "start", "stop", "fetch", "configure-wifi"))
    parser.add_argument("--directory", type=Path)
    parser.add_argument("--experiment-id")
    parser.add_argument("--replace-wifi-profiles", action="store_true")
    configuration = parser.add_mutually_exclusive_group()
    configuration.add_argument("--config", type=Path)
    configuration.add_argument("--worker", action="store_true")
    args = parser.parse_args(argv)
    phase = args.operation
    job: RecordingJob | None = None
    try:
        config = _configuration(args.worker, args.config)
        camera = Hero3Camera(config["host"], config["token"])
        _emit({"state": "running", "phase": phase})
        if phase == "status":
            if bool(args.directory) != bool(args.experiment_id):
                raise CameraError("Status ownership requires directory and experiment ID together", retryable=False)
            if args.directory and args.experiment_id:
                job = RecordingJob(camera, args.directory, args.experiment_id, _emit)
                job.load()
            status = camera.status()
            if job is not None and status.recording and job.data["state"] not in ("start_attempted", "recording", "stop_pending"):
                raise CameraError("Live recording has no shutter ownership", retryable=False)
            _emit({
                "state": "complete", "phase": "recording" if status.recording else "idle",
                "recording": status.recording,
            })
            return 0
        if phase == "configure-wifi":
            wifi = config.get("wifi", {})
            if not isinstance(wifi, dict):
                raise CameraError("Invalid Wi-Fi configuration", retryable=False)
            wifi = cast(dict[str, Any], wifi)
            ssid, key = wifi.get("ssid"), wifi.get("passphrase")
            target_host = wifi.get("target_host")
            if any(value is not None and not isinstance(value, str) for value in (ssid, key, target_host)):
                raise CameraError("Invalid Wi-Fi credential types", retryable=False)
            if ssid is None or key is None:
                if not sys.stdin.isatty():
                    raise CameraError("Wi-Fi credentials require local configuration or a secure terminal", retryable=False)
                ssid = ssid if ssid is not None else getpass.getpass("Wi-Fi SSID: ")
                key = key if key is not None else getpass.getpass("Wi-Fi passphrase: ")
            camera.configure_wifi(
                ssid, key, replace=args.replace_wifi_profiles,
                target_host=target_host,
            )
            _emit({"state": "complete", "phase": "wifi_verified"})
            return 0
        if not args.directory or not args.experiment_id:
            raise CameraError("Operation requires directory and experiment ID", retryable=False)
        job = RecordingJob(
            camera, args.directory, args.experiment_id, _emit,
            preset=config.get("preset"),
        )
        with job.locked():
            match phase:
                case "start":
                    job.start()
                    phase = "recording"
                case "stop":
                    job.stop()
                    phase = "idle"
                case "fetch":
                    job.fetch()
                    phase = "transferred"
                case _:
                    raise CameraError("Unsupported operation", retryable=False)
        _emit({"state": "complete", "phase": phase, "files": job.data.get("files", [])})
        return 0
    except CameraError as exc:
        error = str(exc)
        retryable = exc.retryable
    except (OSError, ValueError, KeyError, TypeError):
        error, retryable = "Camera job failed; inspect local storage or camera configuration", True
    event: dict[str, Any] = {
        "state": "failed", "phase": phase, "error": error, "retryable": retryable,
    }
    if job is not None and job.data.get("cleanup_needed"):
        event["error"] += "; owned camera cleanup needed"
    _emit(event)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
