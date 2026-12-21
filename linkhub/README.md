# LinkHub

LinkHub is the Rust MAVLink transport and diagnostic gateway. It manages the
HTTP API, journal, MAVLink connection, and message-rate configuration exposed
by the current LinkHub binary.

[design/linkhub.md](../design/linkhub.md) owns architecture, journal
semantics, and API semantics. This README stays operational: how to build
LinkHub, launch it, generate the checked protocol artifacts, query a saved
journal, and call the live HTTP API.

## Build

From the repository root:

```powershell
cargo build --manifest-path .\linkhub\Cargo.toml --release
```

The executable is `.\linkhub\target\release\linkhub.exe`.

Bluetooth support, including the DroneBridge BLE transport and the optional
Bluetooth motor backend, is included in ordinary builds.
On Debian/Ubuntu, building requires `pkg-config` and `libdbus-1-dev`; the
executable requires `libdbus-1-3` at runtime. The stack Dockerfile installs
these dependencies. TCP/UDP/serial operation does not require a running Bluetooth
adapter or D-Bus service.

The MAVLink dialect is generated at build time from ArduPilot's own definitions,
vendored in `mavlink-protocol/definitions` (no submodule or network access is needed to
build). LinkHub uses the `mavlink-protocol` crate (`mavlink-core` plus
`mavlink-bindgen`; see [protocol README](mavlink-protocol/README.md)) for framing,
CRC, and message types. LinkHub's [protocol module](src/protocol/mod.rs) owns
transactions and file/log transfer drivers. MAVLink
enumerations and bitmasks appear in JSON as `{"type": "MAV_X_NAME"}` objects and
`" | "`-joined name strings; see
[design/linkhub.md](../design/linkhub.md#mavlink-value-representation).

For iterative development, run a subcommand directly:

```powershell
cargo run --manifest-path .\linkhub\Cargo.toml -- serve --connection tcp:127.0.0.1:5760
```

The development and test profiles keep line-level debug information for
LinkHub while omitting debug information from third-party dependencies. This
reduces normal compile/link time and target-directory growth without affecting
optimized release builds.

MAVLink encoding/decoding and generated-type JSON conversions live in
`mavlink-protocol`, so edits to LinkHub, including its protocol drivers, reuse
the compiled dialect and codec.
Release builds enable incremental compilation for workspace crates and local
path dependencies, reusing compiler work across edits at the cost of additional
target-directory space. Optimization and codegen-unit counts retain Cargo's
defaults. Use development builds for normal iteration.
See [the protocol README](mavlink-protocol/README.md) for the dialect boundary.

## Generate the checked protocol artifacts

`linkhub-clientgen` (`linkhub/clientgen`) generates the Python and TypeScript
types for every message and enumeration in the vendored ArduPilot definitions.
Rerun it after changing `linkhub/mavlink-protocol/definitions`:

```powershell
cargo run --manifest-path .\linkhub\Cargo.toml -p linkhub-clientgen
```

It rewrites `linkhub_client\src\linkhub_client\generated_protocol.py` and
`linkhub-ui\src\generated\protocol.ts`. `cargo test --workspace` fails when
either file is stale, and checks the declared field shapes against what the
dialect serializes for every message.

## Run the service

### Local YAML configuration

Copy [linkhub.example.yaml](../linkhub.example.yaml) to `linkhub.local.yaml`
(gitignored), edit it locally, then launch from the repository root:

```powershell
.\run_linkhub_ui.cmd --config .\linkhub.local.yaml
# Or, with an already built executable:
.\linkhub\target\release\linkhub.exe serve --config .\linkhub.local.yaml
```

The Windows UI launcher also discovers `linkhub.local.yaml` automatically.
All `serve` settings use their flag names as YAML keys, with underscores or
hyphens. Explicit CLI values override YAML; omitted settings retain service
defaults. YAML paths are relative to the YAML file. Service settings no longer
come from `LINKHUB_*` environment variables. The ESP companion launcher still
uses its separate load-cell connection setup and passes its CSV mapping explicitly.
With YAML, configure firewall ports explicitly using
[configure_linkhub_firewall.ps1](../scripts/configure_linkhub_firewall.ps1).

The optional `gopro` section requires explicit `enabled`; its supported
`model` is currently `hero3`. Set `host` and `token` in the same **local** YAML.
Never commit or share that file, and restrict its filesystem permissions.
Omit `preset` to retain camera settings, or select `720p120` for the tested
HERO3 Black preset. `download_originals` defaults to `false`: LinkHub records
the camera source filenames in `gopro.json` without copying MP4 files to the
experiment directory. Set `download_originals: true` to fetch originals.
Launch from a host with camera connectivity, `uv`, and the project environment
available. Credentials travel to the worker through standard input, not process
arguments, browser state, or experiment metadata.

Standalone camera operations use the same local YAML:

```powershell
uv run python -m groundstation.gopro status --config .\linkhub.local.yaml
uv run python -m groundstation.gopro configure-wifi --config .\linkhub.local.yaml
```

Wi-Fi provisioning is explicit and prompts for missing network credentials; it
never changes the host network. Optional `gopro.wifi` settings are `ssid`,
`passphrase`, and `target_host`; the last is needed to verify association at the
reserved LAN address. Provisioning secrets are not sent to runtime workers.
Standalone commands also require `enabled: true`. See [camera ownership and finalization](../design/linkhub.md#artifact-finalization)
for lifecycle, recovery, cancellation, and hardware acceptance limits.

### Common examples

Check a DroneBridge BLE connection without starting the LinkHub service:

```powershell
.\linkhub\target\release\linkhub.exe test-connection `
  --connection ble:DroneBridge `
  --timeout-ms 10000
```

The command exits successfully only after receiving a MAVLink heartbeat. It
does not start the HTTP server. TCP, BLE, serial, and UDP listener checks send
no MAVLink messages; a UDP remote-peer check sends one GCS heartbeat to register
its reply address with the peer (no commands or parameter changes). Use `--connection
tcp:127.0.0.1:5760` for SITL, or `--connection auto` (the default) to scan
serial ports. For serial checks, `--baud` restricts the baud rate;
`--discovery-bauds` selects the ordered baud rates to probe otherwise.

SITL:

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection tcp:127.0.0.1:5760 `
  --data-dir .\simulation\logs\linkhub
```

Hardware auto-discovery:

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection auto `
  --data-dir .\simulation\logs\linkhub
```

DroneBridge BLE:

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection ble:DroneBridge `
  --data-dir .\simulation\logs\linkhub
```

UDP remote peer (for example DroneBridge):

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection udp:192.168.9.143:14550 `
  --data-dir .\simulation\logs\linkhub
```

For exclusive use of a DroneBridge, add its HTTP origin:

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection udp:192.168.9.143:14550 `
  --dronebridge-url http://192.168.9.143 `
  --data-dir .\simulation\logs\linkhub
```

The GCS heartbeat registers LinkHub automatically. On graceful stop, LinkHub
stops sending UDP, clears **all** DroneBridge UDP clients (including its saved
target), and queries the client list to verify it is empty. This is an explicit
exclusive-use option: do not enable it when other UDP clients must be preserved.
It is only supported with the remote-peer `udp:` connection, not `udpin:`.
The same flag is available on `test-connection`; it cleans up after a successful,
failed, or interrupted check.

Use Ctrl+C (or Ctrl+Break on Windows) to stop normally; Unix SIGTERM is also
handled. Forced termination, a crash, or loss of network connectivity cannot
guarantee cleanup. Firmware timeout handling and verification requirements
are described in [UDP lifecycle semantics](../design/linkhub.md#exclusive-dronebridge-udp-lifecycle).

UDP listener:

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection udpin:0.0.0.0:14550 `
  --data-dir .\simulation\logs\linkhub
```

For a listener, configure the sender's UDP destination as this PC's LAN IP and
port 14550, and allow inbound UDP on that port through the host firewall.
`0.0.0.0` is a local bind address, not the destination to enter on the sender.
For DroneBridge WiFi client mode, open its web interface and use the `+` under
**connected UDP clients** to add that destination IP/port. In remote-peer mode, LinkHub's
GCS heartbeat lets compatible bridges learn the return address automatically.
See [DroneBridge WiFi modes](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/wifi-modes)
for its endpoint-registration procedure.
See [UDP transport semantics](../design/linkhub.md#udp-transport) for peer
selection, idle timeout, and delivery guarantees.
Both UDP forms require an explicit numeric IP and port; IPv6 uses brackets,
for example `udp:[::1]:14550`.

Static UI serving:

```powershell
.\linkhub\target\release\linkhub.exe serve `
  --connection tcp:127.0.0.1:5760 `
  --data-dir .\simulation\logs\linkhub `
  --static-dir .\linkhub-ui\dist `
  --no-cache
```

### `serve` flags

Defaults come from `linkhub\src\main.rs`.

| Flag | Default | Meaning |
| --- | --- | --- |
| `--config` | unset | Local YAML defaults for all service settings and optional camera credentials. Explicit CLI settings take precedence. |
| `--connection` | `auto` | `tcp:IP:PORT`, `udp:IP:PORT` (remote peer), `udpin:IP:PORT` (local listener), `ble:DEVICE_NAME_OR_ADDRESS`, bare `IP:PORT` (TCP), `auto`, or a serial-port restriction such as `COM7` / `serial:COM7`. Serial values still go through heartbeat-based discovery. |
| `--dronebridge-url` | unset | Exclusive DroneBridge HTTP origin, e.g. `http://192.168.9.143`. Requires `udp:`. Clears ALL UDP clients and the saved target on graceful stop, then verifies an empty list. Also available on `test-connection`. |
| `--listen` | `127.0.0.1` | HTTP/HTTPS bind address. `run_linkhub_ui.cmd` uses `0.0.0.0` so LAN phones can connect. |
| `--ip` | off | Use a route-selected local IP instead of `<computername>.local` for wildcard listeners. Startup URLs, the HTTPS certificate, and the camera URL/QR code use the same address. Does not change the bind; explicit `--listen IP` takes precedence. |
| `--port` | `8999` | HTTP port. |
| `--https-port` | unset | Also serve over HTTPS with a self-signed certificate kept in `<data-dir>\tls\` (needed for phone cameras). Without YAML, `run_linkhub_ui.cmd` uses `9443`. |
| `--data-dir` | `linkhub-data` | Parent directory where each run creates `<run-id>\run.json` and `<run-id>\journal\`. |
| `--static-dir` | unset | Optional directory served as fallback static assets. |
| `--csv-map` | unset | Enable CSV ingestion using this runtime JSON source/column mapping. See [CSV ingestion](#generic-csv-ingestion). |
| `--no-cache` | off | Sends `Cache-Control: no-store` on every response. |
| `--run-id` | random UUID | Override the per-run UUID. |
| `--flush-ms` | `60000` | Journal flush interval in milliseconds. |
| `--chunk-mb` | `4` | Maximum chunk size in MiB before flushing. |
| `--source-system` | `255` | MAVLink source system ID used by LinkHub-originated messages. |
| `--source-component` | `0` | MAVLink source component ID used by LinkHub-originated messages. |
| `--baud` | unset | Restrict discovery to one baud rate. |
| `--discovery-bauds` | `115200,57600,38400,19200,9600` | Baud list scanned when `--baud` is not supplied. |
| `--discovery-timeout-ms` | `3000` | Heartbeat probe timeout per port/baud candidate. |
| `--motor-name-prefix` | unset | Automatically discover/connect a single matching Bluetooth motor, always initialized off; retry after link loss. |
| `--motor-scan-timeout-ms` | `10000` | Bluetooth motor scan timeout. |
| `--motor-heartbeat-ms` | `500` | Bluetooth motor heartbeat interval. |
| `--motor-max-command-timeout-ms` | `10000` | Maximum allowed motor command timeout. |

### Discovery notes

- The default discovery baud list is `115200,57600,38400,19200,9600`.
- Each candidate gets up to 3 seconds to produce a heartbeat.
- Restricting a port and/or baud never bypasses heartbeat confirmation.
- Serial discovery keeps the successful probe handle open for the live link.
- Open serial connections tolerate empty reads and only treat 5 seconds of
  silence as a lost port.
- `ble:DroneBridge` scans for a matching BLE device name or address (for
  example `ble:10:BD:A3:90:B4:9E`) and connects to
  DroneBridge's GATT serial service (service `0000db32-0000-1000-8000-00805f9b34fb`,
  write `0000db33-0000-1000-8000-00805f9b34fb`, notify
  `0000db34-0000-1000-8000-00805f9b34fb`). Device notifications are passed to the
  MAVLink parser as a byte stream; outgoing bytes are split to the negotiated
  ATT payload size. BLE reconnect attempts rescan for the configured device.
  The DroneBridge ESP32 must be in Bluetooth LE mode and configured for MAVLink
  on its UART.
- `/v1/mavlink/status` reports the current `phase`, `connection`, `port`,
  `baud`, `attempts`, `consecutive_failures`, `last_error_stage`, `error`,
  and the most recent serial `last_scan` report.

## HTTP API usage

### Route inventory

Routes come from `linkhub\src\http.rs`.

| Route | Methods | Notes |
| --- | --- | --- |
| `/health/live` | `GET` | Liveness probe. |
| `/health/ready` | `GET` | Ready when MAVLink is connected and has a heartbeat. |
| `/v1/status` | `GET` | Service/run/journal status. |
| `/v1/csv` | `GET`, `POST` | Latest and recent mapped CSV rows; ingest raw `text/csv` with `?filename=...` when `--csv-map` is configured. |
| `/v1/journal/flush` | `POST` | Flush the active in-memory journal chunk. |
| `/v1/records` | `GET` | Mixed journal view over diagnostic + MAVLink records. |
| `/v1/diagnostics/events` | `GET`, `POST` | Read or ingest diagnostic events. |
| `/v1/mavlink/frames` | `GET`, `POST` | Read decoded frame records or inject raw base64 frames. |
| `/v1/mavlink/messages` | `GET`, `POST` | Read decoded message records or send a decoded message by name/fields. |
| `/v1/mavlink/commands` | `POST` | Execute `COMMAND_LONG` with finite timeout. |
| `/v1/mavlink/message-requests` | `POST` | Request one message by name. |
| `/v1/mavlink/version` | `GET` | Request `AUTOPILOT_VERSION`. |
| `/v1/mavlink/capabilities` | `GET` | Capability summary. |
| `/v1/mavlink/components` | `GET` | Known heartbeat senders. |
| `/v1/mavlink/parameters` | `GET`, `POST`, `PUT` | List all parameters, read a selected batch by name, or set a batch. |
| `/v1/mavlink/parameters/{name}` | `GET`, `PUT` | Read or write one parameter. |
| `/v1/mavlink/message-rates` | `PUT` | Set explicit message-rate requests. |
| `/v1/mavlink/message-rates/{message}` | `GET` | Read one configured message interval. |
| `/v1/mavlink/files` | `GET`, `PUT`, `DELETE` | MAVFTP list/start-upload/remove by `path`. |
| `/v1/mavlink/directories` | `POST` | MAVFTP create-directory operation. |
| `/v1/mavlink/logs` | `GET` | List DataFlash logs. |
| `/v1/mavlink/transfers` | `GET`, `POST` | List upload/download jobs, or start a file/log download. |
| `/v1/mavlink/transfers/{id}` | `GET`, `DELETE` | Poll one transfer; cancel it, or forget it once finished. |
| `/v1/mavlink/transfers/{id}/content` | `GET` | The verified bytes of a completed transfer. |
| `/v1/mavlink/status` | `GET` | Live link + vehicle status snapshot. |
| `/v1/motor` | `GET`, `PUT` | Optional Bluetooth motor status and set-running command. |
| `/v1/motor/stop` | `POST` | Optional Bluetooth motor stop command. |
| `/v1/experiment` | `GET` | The active experiment, including `stopping`, `clock_sync`, monotonic `elapsed_ns` and `snapshot` status, or `{"active": null}`. |
| `/v1/experiment/start` | `POST` | Start an experiment: `{"name": "...", "description": "..."}`. Synchronize LinkHub UTC, then capture parameters, Lua scripts and firmware in the background. Failed synchronization warns and locks browser/CLI arming and motor starts without preventing recording (see [Experiments](../design/linkhub.md#experiments)). Returns 409 `experiment_running` if one is active. |
| `/v1/experiment/prepare-stop` | `POST` | With `{experiment_id}`, latch shutdown and stop the bench motor without closing the recording. See [shutdown semantics](../design/linkhub.md#experiments). |
| `/v1/experiment/stop` | `POST` | With `{experiment_id}`, latch shutdown, stop the bench motor, save `mavlog.json`, and dispatch artifact workers. Repeated requests for the stopped run return its saved result without repeating shutdown; a different active run still rejects stale requests. |
| `/v1/experiment/finalization` | `GET` | Latest unacknowledged artifact job, including after reload or service restart. |
| `/v1/experiment/{id}/finalization` | `GET` | Persisted per-task outcomes, phases, progress, cancellation and retryability. |
| `/v1/experiment/{id}/finalization/retry` | `POST` | Retry unfinished retryable artifacts, not physical shutdown or completed artifacts. |
| `/v1/experiment/{id}/finalization/cancel` | `POST` | Request cancellation of the whole remaining job; required camera stop and journal publication finish first. |
| `/v1/experiment/{id}/finalization/acknowledge` | `POST` | Acknowledge a terminal job without deleting its data. |
| `/v1/experiment/{id}/files` | `GET` | Browsable saved-directory index; nested file URLs download artifacts from that run only. |
| `/v1/experiment/mark` | `POST` | Journal a labelled segment boundary: `{"label": "..."}`. Returns 400 `invalid_mark` for an empty or over-long label; 409 `experiment_not_running` otherwise. |
| `/v1/camera` | `GET` | Phone camera URL and QR code SVG, connected phones, recordings received for the active experiment, and server `now_ns` for freshness checks. |
| `/v1/camera/{device}/heartbeat` | `POST` | Phone camera registration: `{"label": "...", "recording": <experiment id or null>}`. Returns `{"active": ...}`. |
| `/v1/camera/{device}` | `DELETE` | Remove a phone camera registration. Returns `{"removed": bool}`. |
| `/v1/experiment/{id}/video/{stream}` | `POST` | Append chunk `?seq=N[&final=true]` of a phone recording (body is the video bytes, `Content-Type` `video/webm` or `video/mp4`). |
| `/camera` | `GET` | Phone camera recording page (open over HTTPS). |

`GET /v1/motor` returns `available: false` when the backend is disabled.
When enabled, status includes `connected`, `device`, `device_id`, `control_id`, `running`,
`speed_percent` (applied command), `target_speed_percent`, `stopping`, `direction`,
`command_expires_in_ms`, and `error`. Command percentages are not measured RPM.
`PUT /v1/motor` takes `{"experiment_id": "...", "device_id": "...", "control_id": "...", "speed_percent": 10,
"direction": "forward", "timeout_ms": 2000}`; speed is `1..100`, direction is
`forward` only (reverse is rejected), and timeout must be positive and no greater than
`--motor-max-command-timeout-ms`. Use the current status's control ID for an
explicit start, then retain it for that lease's renewals. It changes on connection,
stop, and expiry; stale control IDs and device changes return HTTP 409.
Starts and renewals also require the exact active experiment with `stopping=false`;
see the [server interlock](../design/linkhub.md#bluetooth-bench-motor).
Automatic connection never starts the motor, and ambiguous discovery is rejected;
see [discovery and safety semantics](../design/linkhub.md#bluetooth-bench-motor).
Use `POST /v1/motor/stop` to turn off, not a zero-speed running command.
All targets and stop paths use the Rust-owned smooth profile, with a 5 s
settled full-scale transition. Stop waits for ramp-down; cancelling the request
does not cancel the ramp. Run commands during a stop return HTTP 409.
See [motor lease semantics](../design/linkhub.md#bluetooth-bench-motor).

### Generic CSV ingestion

On Windows, [run_linkhub_esp.cmd](../run_linkhub_esp.cmd) launches the ESP CSV
receiver alongside a configured MAVLink connection. First copy
`loadcell/launch_config.cmd.example` to the ignored `loadcell/launch_config.cmd`
and edit its addresses, or set `LOADCELL_DEVICE_URL` and `LINKHUB_CONNECTION`
in the launching environment:

```powershell
.\run_linkhub_esp.cmd --configure-firewall
```

It detects this PC's IPv4 address on the route to the ESP32, sets and verifies
the ESP32 CSV destination, selects and verifies four-input capture
(A1, A2, B1, B2), and starts the existing UI launcher on HTTP port
8999 with [csv-map.json](csv-map.json) enabled. `--configure-firewall` requests
administrator approval for the existing Private LAN firewall rule; omit it
once that rule is configured. `--build` rebuilds through the normal setup.
An already-correct destination is not rotated or flushed, so pending samples
do not prevent startup while the receiver is offline. Changing to a different
destination still requires the old receiver to accept pending data.
The CSV destination and four-input mode remain configured after exit, including
if LinkHub startup fails; uploads resume when the launcher runs again.
Servo motion and the sample interval are not changed.

Start LinkHub with a runtime mapping, adding these arguments to your usual
`serve` command:

```powershell
--listen 0.0.0.0 --csv-map .\linkhub\csv-map.json
```

The supplied [example mapping](csv-map.json) describes the
[load-cell firmware's two/four-input raw readings, input labels, gains, and timestamps](../loadcell/README.md#configuration-and-csv).
The receiver contains no sensor-specific calibration or schema:

```json
{
  "source": "bench.temperature",
  "sequence_column": "sample",
  "columns": [
    { "column": "sample", "field": "index", "type": "u64" },
    { "column": "temperature", "field": "temperature_c", "type": "number" },
    { "column": "label", "field": "sensor", "type": "string" }
  ]
}
```

`source` identifies the device/feed in the journal. Each ordered entry specifies
the incoming `column`, output `field`, and `type` (`u64`, `number`, or `string`).
`sequence_column` selects a mapped `u64` column for retry deduplication; it
need not be the first column. Change this JSON and restart LinkHub to change
source, names, types, or columns without rebuilding Rust. Invalid mappings
prevent startup. Standard CSV quoting, escaped quotes, and CRLF are supported.
One mapping configures the endpoint per service run.
The optional `time_column` names a mapped string column in
`HH:MM:SS[.fraction]` format (up to nine fractional digits). The ESP32 example
uses `"time_column": "_time"`; malformed clock values reject the batch.
See [CSV timing semantics](../design/linkhub.md#configured-csv-feeds) for
per-batch acquisition-time estimation and clock-discontinuity handling.

On the ESP32 sensor interface (port **88**), set `csv.destination` to
`http://<LinkHub-LAN-IP>:8999/v1/csv` using its
[configuration API or web page](../loadcell/README.md#configuration-and-csv).
The firmware appends `?filename=...`
and sends raw CSV in POST bodies with `Content-Type: text/csv`.
Allow inbound HTTP from the ESP32 through the host firewall; do not enter
`localhost` or `0.0.0.0` as its destination. Configuration changes do not rotate
files or command motion; see the sensor owner documentation for explicit
rotation and pending-batch handling.

`GET /v1/csv` returns `available`, ordered output-field names in `columns`,
`rows_received` (newly accepted rows since service startup), `latest`, and
`recent` (at most five newly accepted rows, oldest first). The count continues
across filenames, excludes headers, rejected rows, and duplicate retries, and
resets to zero on service restart.
Before the first sample, `latest` is `null` and `recent` is empty, never
fabricated zero readings. An accepted reading includes
`source`, `filename`, `received_time_ns` (host ingestion time), `sequence` (journal
sequence), `source_sequence` (device row counter), and a `values` object with
the configured output fields. `sample_time_ns` is the estimated acquisition
time, or null when unavailable; `time_quality` and `clock_epoch` identify its
quality and discontinuities. Values retain device units and calibration;
LinkHub does not infer Newtons or change the raw device time string.
The host timestamp permits clients to detect stale readings.

POSTs are limited to 64 KiB. A matching header may appear alone or with rows;
headerless row batches are also supported. Headers alone do not create a
reading. `filename` is a logical identifier, not a filesystem path: use 1..255
ASCII letters, digits, dots, underscores or hyphens.
The complete batch is validated before journaling: wrong column
counts, invalid UTF-8, non-finite numbers, invalid unsigned counters, and
empty bodies are rejected with HTTP 400. Missing/wrong content types also
return 400; oversized bodies return 413. POST returns 409 when no mapping
is configured.

Successful POSTs return HTTP 200 with `accepted`, `duplicates`, and `cursor`.
Retries are deduplicated by filename and device sequence within the LinkHub
run, so each acquisition file must have a unique filename and increasing
row counters. Latest means the last newly accepted row, not the last retry.
Samples are journaled as `diagnostic.event` records with the configured source,
event `csv.sample`, and structured `filename`/`values` fields. They are
available through the existing diagnostic cursor API and included in active
experiment recordings; no second CSV archive is created. The latest-value
and recent-row cache starts empty on each service run. Duplicate retries do not
change it. The [UI CSVs pane](../linkhub-ui/README.md#csvs-pane) displays this view.

### Common query/body parameters

- Journal-backed `GET` projections use opaque cursors of the form `v1:<sequence>`.
- `/v1/records`, `/v1/diagnostics/events`, and `/v1/mavlink/frames` use:
  `after`, `wait_ms`, `limit`, plus filters such as `classes`, `source`,
  `event`, `level`, `direction`, `message_ids`, and `messages`.
- `/v1/mavlink/messages` uses `after`, `wait_ms`, `limit`, `direction`,
  `message_ids`, `messages`, `collapse`, `max_lag_ms`, `expected_generation`,
  range selectors `since_ns`, `until_ns`, `last_ms`, `through`, and content
  filters `eq` and `contains`.
- `timeout_ms` is accepted by parameter reads/lists, message-interval reads,
  capabilities, version, log list/download, and several POST/PUT bodies.
- `target_system` / `target_component` are accepted where the request is sent
  to a MAVLink target, such as commands, version requests, and message requests.
- `PUT /v1/mavlink/message-rates` accepts a JSON object mapping message names
  to numeric Hz values or `null`. The response reports `message`, `rate_hz`,
  `interval_us`, and `after_cursor` for each configured entry. `0` disables a
  message; `null` asks for the vehicle's default interval, which comes from the
  `MAVn_*` stream parameters and is "off" when those are 0, so it will not
  bring back a stream that another client had requested at runtime. The
  vehicle may refuse a rate (for example 400 Hz on ArduCopter 4.7.1 returns
  `MAV_RESULT_DENIED` and the request fails with 400).
- `GET /v1/mavlink/files` requires `path` and lists a directory. `PUT` starts
  an `ftp_upload` transfer and returns its record with HTTP 202; downloads are
  transfers too (below).
- Parameter names are trimmed and uppercased, then must match
  `[A-Z][A-Z0-9_]{0,15}`. Malformed names are rejected before LinkHub sends a
  MAVLink parameter request.

### Transfers

Downloads run as background jobs, so one HTTP request never has to outlive a
slow or lossy radio link: start, poll, then collect.

```
POST   /v1/mavlink/transfers   {"kind":"ftp_download","path":"/APM/LOGS/00000017.BIN"}
POST   /v1/mavlink/transfers   {"kind":"log_download","log_id":17}
PUT    /v1/mavlink/files?path=/APM/scripts/rawes.lua   raw file bytes; starts ftp_upload
GET    /v1/mavlink/transfers/{id}           progress, rate, loss stats
GET    /v1/mavlink/transfers/{id}/content   200 bytes | 409 not complete | 410 evicted
DELETE /v1/mavlink/transfers/{id}           202 cancel requested | 200 finished job removed
```

- `ftp_download` accepts `verify_crc` (default `true`) and `stall_timeout_ms`
  (default 15000, fail after this long without a contiguous byte).
- `ftp_upload` reports the acknowledged contiguous byte count, retries, and
  rate; it completes only after the remote CRC matches the uploaded bytes.
- `log_download` accepts `packet_timeout_ms` (default 2000) and `max_retries`
  (default 10).
- `POST` returns `202` with a status object: `id`, `kind`, `target`, `state`
  (`queued`, `running`, `complete`, `failed`, `cancelled`), `total_bytes`,
  `done_bytes`, `received_bytes`, `elapsed_ms`, `rate_bytes_per_s`, `error`,
  `content_available` and `stats`.
- `stats` counts `packets_received`, `duplicate_packets`, `gaps`,
  `requests_sent`, `bursts`, `repair_requests`, `retransmits`, `timeouts` and
  `naks`. Duplicates should stay near zero and `gaps` track link loss.
- Content is only released after the transfer completes, and after the CRC
  check for MAVFTP, so a truncated download is never mistaken for a whole one.
  LinkHub keeps the last 32 finished transfers within 128 MiB.
- Transfers are serialized per protocol: one MAVFTP job at a time (queued jobs
  wait), and DataFlash downloads run alongside MAVFTP.
- MAVFTP uses `BurstReadFile` (the autopilot streams up to 2000 chunks per
  request) and repairs holes with a few pipelined reads, then always sends
  `TerminateSession`. Virtual `@` files (such as `@PARAM/param.pck`) report
  an estimated size, so their reads end at the data's actual end. DataFlash downloads re-request only the first missing
  range. Each transfer also journals `linkhub.transfer` diagnostics
  (`transfer.started`, `.complete`, `.failed`, `.cancelled`) with the final
  stats, so `linkhub query diagnostics` shows how a run went.

### Status snapshots

`GET /v1/mavlink/status` serializes the live `LinkStatus` plus:

- `cursor`: the current journal tail as `v1:<sequence>`;
- `sim_clock`: the latest simulation clock snapshot;
- `generation`: `v1:<run-id>:<clock-epoch>`.

The status object includes:

- connectivity and target state: `connected`, `ready`, `phase`, `connection`,
  `port`, `baud`, `native_usb` (the serial port is the flight controller's own
  USB, identified by an ArduPilot-board USB vendor ID; its baud is nominal),
  `clock_epoch`, `target_system`, `target_component`,
  `base_mode` (bitmask string), `custom_mode` (integer), `system_status`
  (enumeration object), `latest_time_boot_ms`;
- counters: `received_messages`, `transmitted_messages`, `received_bytes`,
  `transmitted_bytes`, `dropped_frames` (frames that passed their CRC but did not
  decode as a typed dialect message, for example an unknown enum value);
- rate samples: `rx_bps`, `tx_bps`;
- per-message-name breakdown: lifetime `received_bytes_by_message` /
  `transmitted_bytes_by_message` (bytes) and windowed `rx_bps_by_message` /
  `tx_bps_by_message` (bits per second, keyed by MAVLink message name such as
  `ATTITUDE`);
- troubleshooting fields: `last_received_ns`, `error`, `last_error_stage`,
  `last_error_ns`, `attempts`, `consecutive_failures`, `connected_since_ns`,
  `last_scan`.

`rx_bps` and `tx_bps` are measured from validated MAVLink frame bytes, sampled
once per second, averaged over the most recent 3-second window, and reported as
`null` while disconnected and until the first sample after reconnect. The
per-message rate maps use the same window and are empty while disconnected;
message types with no traffic in the window are omitted.

### Example requests

Read a selected group of parameters without fetching the entire table:

```powershell
Invoke-RestMethod -Method Post `
  -Uri http://127.0.0.1:8999/v1/mavlink/parameters `
  -ContentType application/json `
  -Body '{"names":["SERVO9_MIN","SERVO9_MAX","RAWES_YAW_SLP"],"timeout_ms":15000,"retries":2}'
```

Returns `{"parameters":[...]}` with typed records in requested order.
Timeout/retry and validation semantics are owned by
[Parameter values](../design/linkhub.md#parameter-values).

Read readiness and live transport state:

```powershell
Invoke-RestMethod http://127.0.0.1:8999/health/ready
Invoke-RestMethod http://127.0.0.1:8999/v1/mavlink/status
```

Read recent received attitude messages:

```powershell
Invoke-RestMethod `
  "http://127.0.0.1:8999/v1/mavlink/messages?last_ms=120000&messages=ATTITUDE&direction=rx&limit=100"
```

Read one parameter:

```powershell
Invoke-RestMethod `
  "http://127.0.0.1:8999/v1/mavlink/parameters/RAWES_MODE?timeout_ms=3000"
```

Set one parameter:

```powershell
Invoke-RestMethod `
  -Method Put `
  -ContentType "application/json" `
  -Body '{"value":1,"type":{"type":"MAV_PARAM_TYPE_INT32"},"timeout_ms":3000}' `
  http://127.0.0.1:8999/v1/mavlink/parameters/RAWES_MODE
```

Flush the journal:

```powershell
Invoke-RestMethod -Method Post http://127.0.0.1:8999/v1/journal/flush
```

## Query a saved run

`linkhub query` reads immutable `.lhc` chunks directly. The positional path may
be:

- a run directory containing `journal\`;
- the `journal\` directory itself; or
- a data directory containing exactly one run.

Root syntax:

```powershell
.\linkhub\target\release\linkhub.exe query <path> [--after <sequence>] [--through <sequence>] <subcommand>
```

`--after` and `--through` bound the offline scan in journal-sequence space.
Offline queries do not read a running process's in-memory active chunk.
For a live disk-based check, call `POST /v1/journal/flush` first; use live
HTTP reads when the current unflushed tail is needed. Force-stopping a service
can lose the unflushed tail even though graceful shutdown normally flushes it.

### Subcommands

| Subcommand | Key flags | Meaning |
| --- | --- | --- |
| `types` | none | Count first/last occurrence per message type + direction. |
| `show` | `--type`, `--dir`, `--since`, `--until`, `--eq`, `--contains`, `--fields`, `--limit`, `--json` | Print matching decoded MAVLink messages. |
| `count` | `--type`, `--dir`, `--since`, `--until`, `--eq`, `--contains`, `--by` | Count matches, optionally grouped by one field. |
| `stats` | `--type`, `--dir`, `--since`, `--until`, `--eq`, `--contains`, `--field` | Numeric min/max/mean/median/stdev for one field. |
| `armed` | none | Print armed/disarmed transitions from received heartbeats. |
| `statustext` | `--since`, `--until`, `--min-severity` | Print reassembled `STATUSTEXT` lines. |
| `nvf` | `--name`, `--dir`, `--since`, `--until` | Print `NAMED_VALUE_FLOAT` rows. |
| `param` | `--id`, `--since`, `--until` | Print parameter traffic. |
| `diagnostics` | `--source`, `--event`, `--level`, `--contains`, `--limit`, `--json` | Read structured diagnostic events. |

Examples:

```powershell
.\linkhub\target\release\linkhub.exe query `
  .\simulation\logs\linkhub\RUN_ID types
.\linkhub\target\release\linkhub.exe query `
  .\simulation\logs\linkhub\RUN_ID show --type ATTITUDE --dir rx --limit 20 --json
.\linkhub\target\release\linkhub.exe query `
  .\simulation\logs\linkhub\RUN_ID diagnostics --source linkhub.link
```

`show --json` emits one decoded record per JSON line.

## Message-rate and bandwidth status

Implemented today:

- explicit rate requests through `PUT /v1/mavlink/message-rates`;
- RX/TX throughput measurement from validated MAVLink frame bytes;
- 1-second sampling with a 3-second moving average window;
- `rx_bps` / `tx_bps` reported as `null` while disconnected.

The browser has its own explicit connection/baud-selected display profiles;
see [UI telemetry behavior](../linkhub-ui/README.md#telemetry-behavior).
These are not automatic LinkHub congestion management.

Proposed, not implemented in LinkHub:

- transport-owned USB/radio bandwidth profiles;
- priority tiers;
- rate leases;
- adaptive shedding or automatic delivered-rate arbitration.

## Repository scripts

The repository also contains `scripts\linkhub_stress.py` for LinkHub HTTP and
telemetry stress testing.
