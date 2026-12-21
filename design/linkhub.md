# LinkHub Architecture

LinkHub is the Rust transport and diagnostic gateway used by the current
RAWES MAVLink stack.

## Ownership

One LinkHub process owns each configured physical link. For MAVLink this means:

- one TCP, UDP peer/listener, serial, or BLE transport;
- one GCS heartbeat source;
- one outbound frame writer;
- one component and capability model;
- one transaction-correlation layer;
- one message-rate configuration owner;
- one lossless record of every complete RX and TX frame accepted by LinkHub.

Clients use finite HTTP/JSON requests and do not link a MAVLink implementation.

The DroneBridge BLE transport (`ble:DEVICE_NAME_OR_ADDRESS`) connects as a BLE central to
the ESP32 GATT serial service. Notification payloads and writes are treated as
one raw MAVLink byte stream; outgoing writes are fragmented to fit the
negotiated ATT payload size. BLE support is built into LinkHub. The BLE
peripheral must be advertising, in Bluetooth LE mode, and configured to forward
MAVLink from its UART.

### UDP transport

`linkhub/src/udp.rs::UdpStream` adapts datagrams to the common MAVLink frame
reader/writer:

- `udp:IP:PORT` binds an ephemeral local port and sends only to that configured
  remote peer. Incoming datagrams from other addresses are ignored.
- `udpin:IP:PORT` binds the given local address and pairs with the sender of
  the first non-empty datagram. Sends wait until a peer is paired; other
  senders are then ignored. (Pairing only selects the peer — it does not
  authenticate it or imply a heartbeat.)
- Each datagram is buffered whole, so the frame reader can consume it in
  smaller reads. Empty datagrams are ignored.
- With a peer selected (always for `udp:`, after pairing for `udpin:`), five
  seconds without a datagram from it ends the transport; the normal reconnect
  and generation-change handling follows. An unpaired listener waits
  indefinitely.
- UDP adds no reliability, ordering, or retransmission. Command/parameter
  retries happen in the protocol layer above, and a successful local send is
  not a vehicle acknowledgement.

Connection forms require numeric IP/port addresses; IPv6 uses brackets.
See the [service examples](../linkhub/README.md#run-the-service) for remote
DroneBridge registration and listener setup.

### Exclusive DroneBridge UDP lifecycle

`--dronebridge-url` (or YAML `dronebridge_url`) is an explicit **exclusive-use** option, accepted only
with a remote-peer `udp:` connection. It queries the bridge's client list
before startup. On graceful service exit, LinkHub stops its transport writer,
clears **all** bridge UDP clients including the saved target, and queries the
list again to verify it is empty. The standalone connection check also attempts
cleanup after success, failure, or interruption.

`linkhub/src/dronebridge.rs` talks to the bridge's HTTP origin (no redirects,
no proxy) and checks that the reported client count matches the list. Some
bridge firmware clears the list without answering the DELETE request, so a
timeout is accepted only if the follow-up query shows an empty list; HTTP
errors or remaining clients are reported as cleanup failures.

Do not enable this option on a shared bridge. A killed process, a crash, or
lost HTTP access to the bridge skips cleanup; check the bridge afterwards.

Graceful signals are Ctrl+C, Windows Ctrl+Break, and Unix SIGTERM. Calibration
gives its owned LinkHub process a Windows process group and sends Ctrl+Break
(SIGTERM on Unix), allowing verified cleanup before it exits. Failed cleanup
is logged and causes a nonzero process exit.

## Unified journal

Raw transport facts and diagnostics share one globally ordered journal. Record
classes currently include:

- `mavlink.rx`;
- `mavlink.tx`;
- `diagnostic.event`.

Every record has a global sequence, ingestion timestamp, optional correlation
ID, and versioned payload. HTTP cursors are opaque encodings of the global
sequence.

The journal actor is the only sequence allocator and chunk writer. Records
accumulate in an in-memory chunk. A chunk is written as one immutable `.lhc`
file when it reaches the configured record/byte limit (4096 records / 4 MiB)
or the 60-second flush interval. Live readers never wait for a flush: HTTP
reads merge flushed chunks with the in-memory chunk. Each file is the magic
`LHCHNK02`, the minimum and maximum host ingest time (two little-endian `u64`
nanosecond values), then the MessagePack chunk; time-range reads use this
header to skip files without decoding them. Files with any other magic are
rejected rather than skipped. LinkHub does not fsync or repair partial tail
files. A clean shutdown flushes the active chunk.

The actor builds an in-memory index from chunk filenames and headers when it
opens the journal and adds each new chunk only after the file has been renamed
into place. Live reads seek by sequence and time without rescanning the
directory or reopening old headers. For a replay, the actor snapshots both
the matching indexed paths and the active records in one step, so a periodic
flush cannot introduce duplicates or gaps. Public reads are finite batches;
LinkHub keeps no per-client subscription or queue.

## Diagnostics

All producers use the same `DiagnosticEvent` envelope:

- run ID;
- source and source-instance ID;
- monotonic source sequence for idempotency;
- source wall and monotonic timestamps;
- optional simulation timestamp and quality;
- level, category, stable event name, and human message;
- correlation and causation IDs;
- structured fields;
- related global journal sequences.

External retries are deduplicated by `(run_id, source_instance,
source_sequence)`. A diagnostic operation can reference the exact MAVLink RX or
TX sequences that caused it.

LinkHub can optionally serve compiled static browser assets from the directory
configured by `--static-dir` or YAML `static_dir`. Static serving is a
deployment convenience only: browser applications still use the same finite
HTTP/JSON API.

## HTTP API

The route/method inventory and request examples are in
[linkhub/README.md](../linkhub/README.md#route-inventory) (source:
`linkhub/src/http.rs`). This document covers what the routes mean.

File transfers are jobs rather than long-lived or streamed responses because
HTTP cannot reliably represent link stalls or mid-body failures. A job's
progress and loss statistics are its own state and it survives client
disconnects. Download content is released only once it is whole and verified;
uploads complete only after the remote CRC matches. The application job registry
lives in `linkhub/src/transfer/` and scheduling in
`linkhub/src/operations/mod.rs`; MAVFTP/DataFlash engines live in
`linkhub/src/protocol/`.

Route-by-route invocation examples, request bodies, and CLI usage live in
[linkhub/README.md](../linkhub/README.md); this document keeps the shared API
semantics.

Before any vehicle heartbeat, MAVLink status has an empty `base_mode` mask and
`system_status=UNINIT`; generated dialect flag defaults must not imply an armed
vehicle. Consumers must still use connection/readiness and observed heartbeats
to distinguish unknown state from confirmed disarmed state.

### Configured CSV feeds

`--csv-map` loads a JSON source/column mapping at startup for the generic
`/v1/csv` HTTP receiver. The mapping, not Rust code, owns incoming column order,
output field names, value types, the unsigned sequence column, and an optional
`time_column` containing a device time-of-day string. The checked
example describes ESP32 strain measurements, but the receiver is sensor-agnostic.
Invalid mappings fail startup; malformed batches are validated before any rows
are accepted. Header-only uploads acknowledge file creation without fabricating
measurements.

Accepted rows become ordinary `diagnostic.event` records with event `csv.sample`
and the configured source. The existing journal owns ordering, persistence,
retry deduplication (source, filename, device sequence), cursor reads, and
experiment inclusion. There is no separate CSV transport archive. A per-run
five-row cache exposes recent and latest mapped values and host receive time without
claiming a device clock, units, or freshness. Its `rows_received` counter tracks
newly journaled samples across filenames during the service run, excluding
headers, rejected rows, and duplicate retries; restart resets it.
Rows are journaled immediately on batch arrival, never replayed at device pace.
For periodic feeds with `time_column`, `sample_time_ns` estimates host-aligned
acquisition time by anchoring the final row in each periodic batch to its
receipt time and preserving the other rows' relative device-clock spacing.
Each batch gets a fresh anchor; the device's absolute clock and date are not
treated as synchronized. `received_time_ns` stays the separate batch receipt
time. The raw mapped time string is retained unchanged.

Midnight is unwrapped using the nearest time-of-day difference (within 12 hours).
Backward clock jumps or a restarting row counter with forward-moving device time
begin a new `clock_epoch` and flag `time_quality=clock_reset`. Counter restarts
can occur inside a batch when the ESP changes CSV files; the final row, not the
largest counter, remains the batch's receipt anchor.
Older sequence rows are flagged `out_of_order` without advancing clock state.
If their epoch cannot be determined after a reset, or a device timestamp would
place a sample after batch receipt, acquisition time is `null`, not fabricated.
Feeds without `time_column` expose null acquisition time with quality
`unavailable`. Duplicate retries never advance the clock state. These timing
fields are present on both CSV readings and journal event fields; estimates
are not proof of synchronization with MAVLink.
HTTP ingestion works independently
of MAVLink readiness. It never commands or reconfigures the sending device.
See [CSV usage and mapping format](../linkhub/README.md#generic-csv-ingestion).

### Bluetooth bench motor

`--motor-name-prefix` enables background discovery on the server's Bluetooth
adapter. An absent adapter or motor does not prevent MAVLink service startup.
After each failed discovery/connection attempt LinkHub waits two seconds before
retrying. It connects only when exactly one advertised name matches the prefix;
zero or multiple matches are explicit errors in status and the journal.
Discovery stops while connected. The Nordic UART service is verified at
connection time, and connection initialization sends only the disabled/off
command. Bluetooth loss releases the handles and resumes discovery.
Automatic connection and reconnection never start or resume the motor.

Every running command includes the active `experiment_id`, connected `device_id`, current `control_id`, speed percentage,
direction, and a finite lease duration. The current motor is forward-only;
reverse requests are rejected. LinkHub rejects commands for a different device.
Motor operations and the supervisor are serialized.
The server serializes experiment start/shutdown with motor command acceptance.
Starts and renewals require the exact active experiment ID and `stopping=false`;
without experiment logging configured they are also rejected. Stop remains
available without an experiment. These checks cover the Bluetooth bench motor,
not the separate raw MAVLink command/frame endpoints.
The opaque control ID changes on connection, stop, and lease expiry. Delayed
commands from a previous control session are rejected, even after a stop has
completed or the same device has automatically reconnected. Only an explicit
browser **Start** click acquires the current control ID for lease renewal;
status polling, slider changes before starting, and reconnection do not.

Speed requests are targets, not immediate writes. A Rust-owned motion profile
limits command rate to 25 percentage points/s and changes in that rate to
25 percentage points/s². A settled 0-to-100% or 100-to-0% transition takes
5 seconds: 1 second increasing ramp rate, 3 seconds at maximum rate, and
1 second reducing ramp rate. Smaller moves are shorter. Retargeting preserves
the current command and ramp rate, including when a new target requires first
slowing the old ramp before moving toward the new target. Repeated lease renewals
do not reset the profile. Output is quantized to the motor protocol's integer
percentages. The supervisor advances at most one 20 ms profile step per tick;
delays extend the move rather than causing catch-up jumps.

Explicit stop, lease expiry, and graceful service
shutdown all target zero through this profile. A stop cannot be interrupted by
a running command; wait for off before explicitly restarting. Stop requests wait
for profile completion, but cancelling their HTTP handler does not cancel the
stop: the supervisor continues it. Heartbeats continue during ramp-down.
The drive-disable command (`S:0;E:0;B:0`) is sent only after the command profile
reaches zero, not at the beginning of a stop. Braking is disabled for both
connection initialization and all stop paths, allowing residual rotation to coast.
Status distinguishes applied `speed_percent`,
`target_speed_percent`, and `stopping`; none is measured RPM.

Lease expiry is checked on the profile tick, independently of the configured
heartbeat interval (500 ms by default). Browser failure therefore starts a
controlled stop after expiry rather than leaving an indefinitely renewed command.
These are command-shaping guarantees while LinkHub and Bluetooth are operational,
not verified acceleration, tooth force, Bluetooth delivery, or physical stopping.
A zero command does not establish zero mechanical RPM. Link loss, process crash,
power loss, and the motor controller's own watchdog/braking behavior need
motor-firmware/hardware protection. Write failures are reported as unconfirmed
motor state; LinkHub does not send an abrupt brake as an error fallback.
On link/write failure the supervisor exits and releases the Bluetooth peripheral
and adapter handles. Cleanup failures are logged without clearing the original
unconfirmed motor state. Automatic reconnection acquires fresh handles and
initializes the motor off; it never resumes the previous command.

The browser renews a 2 s lease every 500 ms only for a motor it explicitly
started. Hiding the tab, leaving the page, or a request failure revokes
renewal and attempts a stop. Collapsing panel details does not revoke the lease:
the compact row retains its speed and Stop controls. A suspended browser must
not revive an expired lease, and expanding details never starts or adopts a running motor.
Renewal remains tied to the same active experiment and its completed snapshot.
Camera verification is required to start the motor, not to renew its lease.
UI operation is described in the [motor panel guide](../linkhub-ui/README.md#bluetooth-motor-panel).

The controller journals its state changes as diagnostics with source
`linkhub.motor` and category `motor`, so they share the MAVLink timeline and
appear in an experiment's `mavlog.json`:

| Event | Fields | When |
|---|---|---|
| `motor.connected` | `device`, `device_id` | A device connects (initialized off) |
| `motor.command` | `device_id`, `speed_percent`, `direction`, `timeout_ms` | A command starts the motor or changes its target or direction |
| `motor.stop_requested` | `reason` (`request`, `command_expired`, `disconnect`) | A controlled ramp-down of a running motor begins |
| `motor.stopped` | | The ramp reaches zero and the safe-stop command is written |
| `motor.disconnected` | `device`, `error` | A connected device is disconnected (warning when disconnect failed) |
| `motor.error` | `error` | A Bluetooth operation fails and motor state is unconfirmed (error level) |

Lease renewals that keep the same target and direction are not journaled.
Query them with `linkhub query <dir> diagnostics --source linkhub.motor`.

Generic records, diagnostics, raw MAVLink frames, and decoded MAVLink messages
are finite projections over the same cursor space. Every journal-backed GET
projection accepts an explicit `after` cursor and returns:

- a bounded `records` array;
- `next_cursor`, the last journal position scanned even when no record matched;
- `next_clock`, the LinkHub simulation-clock snapshot at that cursor.

For received MAVLink frames, `ingest_time_ns` (exposed as
`received_time_ns` by decoded-message reads) is captured per frame immediately
after the frame reader returns, before the receive queue and journal processing.
It is not the browser poll time or the journal flush time. Other records are
stamped when submitted to the journal. Sequence numbers define journal order;
timestamps can be out of order across producers or after a wall-clock step.
Transport, driver and frame-reader buffering can still delay receipt relative
to vehicle generation. The yaw chart preserves these receipt times for
timestamp-less PID, RPM and ESC messages without fitting evenly spaced times;
vehicle-stamped streams retain their vehicle-clock alignment.

The projection-specific filter surface is:

- `GET /v1/records`: `after`, `classes`, `source`, `event`, `level`,
  `direction`, `message_ids`, `messages`, `wait_ms`, `limit`;
- `GET /v1/diagnostics/events` and `GET /v1/mavlink/frames`: the same filter
  model, projected to only diagnostic or only MAVLink-frame records;
- `GET /v1/mavlink/messages`: `after`, `direction`, `message_ids`, `messages`,
  `wait_ms`, `limit`, `collapse`, `max_lag_ms`, `expected_generation`,
  one-shot range bounds `since_ns`, `until_ns`, `last_ms`, `through`, plus
  decoded-field/content filters `eq` and `contains`.

An optional bounded `wait_ms` keeps one HTTP request open until a match arrives
or the deadline expires. It does not create server-side subscription state.
Response `limit` bounds the number of matching records; LinkHub never advances
`next_cursor` past a matching record it did not return. Raw frame bodies are
base64 in JSON; completed journal chunks keep the original binary frame bytes.
Journal traversal is also bounded independently of the response limit. A sparse
filtered read can therefore return an empty batch with an advanced cursor before
reaching the live tail; clients continue from `next_cursor` rather than
rescanning irrelevant high-rate telemetry.

Decoded-message reads accept `collapse=true` for consumers that only need
current state. Within each bounded batch, LinkHub keeps the newest recognized
snapshot per link, direction, sender, message type, and message-specific key
(for example `NAMED_VALUE_FLOAT.name` or `PID_TUNING.axis`). Event and
transaction messages such as `STATUSTEXT`, `COMMAND_ACK`, parameter traffic,
and file transfers are never collapsed.

Python clients do not mirror the journal in a local message queue and do not
retain a global receive cursor. Each logical operation owns an opaque cursor and
passes it explicitly on every finite batch read. Heartbeat-derived mode/arming
state and the latest vehicle boot time are exposed by
`/v1/mavlink/status`, so polling state never depends on which telemetry a client
chooses to consume.

`/v1/mavlink/status` also exposes `generation = v1:<run-id>:<clock-epoch>`.
The run ID changes when the service is replaced; the clock epoch changes both
when the MAVLink transport (re)connects -- including after a vehicle reboot --
and the moment a previously live connection drops, so the token changes as
soon as the link becomes untrustworthy rather than only once it is
reacquired. Browser clients use this ETag-like value to invalidate
reconstructed command and telemetry state. It intentionally does not include
the journal cursor.

The same status snapshot includes lifetime `received_bytes` and
`transmitted_bytes` counters for validated MAVLink frames (including protocol
headers, checksums, and signatures), plus `rx_bps` and `tx_bps` in bits per
second. These exclude UART framing, TCP/IP overhead, and radio framing.
The link-owning task samples counters once per monotonic second and averages
over the latest three seconds (the available shorter window during startup).
Sampling uses actual elapsed time, including scheduler delays, and continues
while idle so rates decay to zero. Rates are null while disconnected and
until the first sample after reconnect; lifetime counters are retained.
The same status snapshot breaks bytes and rates down by MAVLink message name
(`received_bytes_by_message`, `transmitted_bytes_by_message`,
`rx_bps_by_message`, `tx_bps_by_message`) using the same sampler and window;
idle message types are omitted from the rate maps.
The browser only formats this snapshot, never estimates rates from its
filtered/collapsed telemetry stream or HTTP response sizes.

A multi-step sequence that polls for a state transition across several
requests (e.g. confirming arm/disarm) can pass its captured `generation` as
`expected_generation` on `GET /v1/mavlink/messages`. LinkHub itself aborts
that read with `409 generation_changed` the moment its live generation no
longer matches, instead of returning a batch -- so the caller can stop
immediately rather than keep polling a link, or a vehicle, it can no longer
trust. `calibrate`'s arm/disarm sequences (`calibrate/hw.py`) use this so an
unexpected mid-sequence service restart, serial reconnect, or vehicle reboot
aborts the sequence instead of silently waiting out its timeout. Do not pass
`expected_generation` for single, one-shot reads -- they have no state to
protect.

### Experiments

`linkhub/src/experiment.rs` owns at most one active experiment per service.
`POST /v1/experiment/start` first synchronizes LinkHub's application-local UTC
clock, then creates the experiment directory
`<data-dir>/experiments/<UTC>_<name-slug>_<id8>/` and writes
`experiment.txt` there with the entered name and description, the UTC start
time, the experiment ID, the run ID and the client's optional
`telemetry_profile` (the UI sends its active profile). It then records the
journal cursor and journals an `experiment.started` diagnostic marker. If the
directory or text file cannot be created, start fails and no experiment
begins. The returned experiment includes `directory`, `telemetry_profile`,
`snapshot`, `clock_sync` and monotonic `elapsed_ns`.

The UI shows a startup modal while the request and readiness checks run, with
indeterminate progress bars for pending tasks (not estimated percentages). It
closes automatically only after synchronized clock, completed vehicle snapshot,
and verified connected camera recordings (or a confirmed absence of cameras).
Failed checks remain visible; the operator can close the dialog or stop the
experiment, while arming and motor starts remain locked.
The UI reserves startup before checking previous finalization, so concurrent
Start or Stop actions cannot race that check. A failed experiment-status poll
invalidates cached readiness until a fresh successful check. Once the server
accepts startup, disconnecting the HTTP client does not cancel it; reconnect
and inspect the active experiment rather than assuming the request failed.
GoPro startup reserves its operation lock before scheduling the background
request, so an immediate Stop cannot overtake it and leave a late recording.

#### Experiment clock

`linkhub/src/clock.rs` queries three NTP pool servers concurrently using
`sntpc` and its Tokio adapter. Each DNS lookup and UDP exchange together have
a four-second timeout. The lowest-round-trip valid response establishes a UTC
anchor advanced with Rust `Instant`; Windows/Linux system time is never set.
The request's own timestamps also use a monotonic anchor, so an operating-system
clock adjustment during the exchange does not corrupt its offset calculation.
The host calendar must be approximately correct for NTP-era reconstruction.

Synchronization succeeds on a valid response from a synchronized server; there
is **no offset, round-trip or uncertainty acceptance threshold**. This is
ordinary unauthenticated Internet NTP, not a guarantee of absolute accuracy.
A successful sample younger than 60 seconds is reused on another start to avoid
excessively polling public servers. Older samples require a new exchange.
There is no periodic re-anchoring during an experiment.

`clock_sync.state` is `synchronized` (with server address, `offset_ns`,
`round_trip_ns`, stratum and `synchronized_at_ns`) or `failed` (with error).
This status is included in `experiment.txt`, the `experiment.started` marker,
the active API response, and the saved experiment header. A failed attempt
still starts recording, emits a warning, and leaves browser/CLI arming and
motor starts locked through the same shared prerequisite checks as snapshots
and video. Marking and stopping remain available. A previous successful anchor
can continue as holdover after failure, but never makes the new attempt report
success. Before the first success, timestamps use the host system clock and
must not be treated as NTP-synchronized.

The shared per-journal clock supplies host ingest timestamps, immediate MAVLink
receive capture, CSV receive time and local experiment/link/motor/transfer
metadata. Device/source timestamps are preserved. Previously written records
are not retimed; anchoring between experiments can move UTC backwards, so the
journal sequence remains the canonical ordering. The UI displays server elapsed
time advanced by a monotonic timer rather than subtracting the browser clock.
Camera status includes `now_ns` so video freshness checks use the same clock as
server upload timestamps.

#### Vehicle event timestamps

LinkHub sends `TIMESYNC` requests once per second after discovering the vehicle.
Replies must match the pending request and the selected autopilot's system and
component IDs. Exchanges use host monotonic time, not the operating-system clock.
Responses with round trips above 250 milliseconds are discarded. After three
consistent samples, the lowest-round-trip sample in a ten-second window maps
vehicle boot timestamps to host monotonic time; the existing NTP UTC anchor then
maps that event instant to UTC. The mapping is refreshed rather than extrapolating
a long-lived oscillator-drift estimate.

Each received journal record and telemetry API record carries `event_time`:
`time_ns`, `quality`, `clock_epoch`, `round_trip_ns`, and `sync_age_ns`.
The original `ingest_time_ns` / `received_time_ns`, vehicle fields, and journal
ordering remain unchanged. The saved experiment export retains this metadata;
`query show --json` exposes it as `_event_time`.
`clock_epoch` counts vehicle-clock discontinuities within a connection; combine
it with the record's `sim_clock.epoch` to distinguish reconnects.

Only `quality=synchronized` identifies vehicle-derived UTC. Other qualities
explicitly identify receive-time fallback: no source timestamp, acquiring,
stale (no accepted exchange for five seconds), no NTP UTC anchor, or clock
discontinuity. Timestamp-less messages such as `PID_TUNING` and `STATUSTEXT`
remain receive-timed. Supported boot timestamps are `time_boot_ms` and
`time_usec` in `SERVO_OUTPUT_RAW`, `DEBUG_FLOAT_ARRAY`, and `DEBUG_VECT`;
32-bit boot counters are unwrapped relative to the synchronization samples.
Other `time_usec` fields are not assumed to be boot timestamps.

Reconnects discard the mapping. Backward boot time or inconsistent clock advance
starts a new vehicle-clock epoch and requires reacquisition. Accelerated/paused
SITL clocks fail the same consistency checks; synchronized UTC is only meaningful
for approximately real-time clocks. Event times implausibly ahead of receipt or
more than ten seconds behind it are receive-timed instead.

Round trip and sample age are diagnostics, not guaranteed error bounds.
Asymmetric link delays, source timestamp resolution, NTP error, and oscillator
drift limit accuracy. NTP synchronization retains the acceptance and holdover
semantics described above; this feature does not strengthen NTP accuracy claims.

#### Vehicle snapshot

Start then captures the vehicle configuration in the background:
`AUTOPILOT_VERSION`, the full parameter table via MAVFTP
`@PARAM/param.pck?withdefaults=1` (saved raw as `param.pck` and decoded to
`parameters.json`, with `default` only where it differs from the value), and
every `*.lua` file in `/APM/scripts` (saved under `scripts/`, CRC-verified).
Script names must be plain filenames, without drive prefixes or path separators;
existing snapshot script files are never overwritten. Violations fail the snapshot.
`snapshot.json` records the firmware, parameter count, each script's size and
SHA-256, any error, and `message_intervals`: the vehicle's own
`MESSAGE_INTERVAL` on this link for the analysis streams (attitude, attitude
target, servo output, PID tuning, RPM, ESC telemetry, vibration, battery). A
rejected interval query is recorded per stream and does not fail the
snapshot. The experiment's `snapshot` reports `state`
`capturing`, `complete` or `failed`; the outcome is journaled as
`experiment.snapshot` before the state changes, so it appears in
`mavlog.json`. Without a MAVLink link the snapshot fails. Parameter writes
during the experiment remain visible as `PARAM_SET`/`PARAM_VALUE` records.
A snapshot still running at stop finishes writing its files afterwards. The
snapshot also lists the onboard (DataFlash) logs present at the start.

`POST /v1/experiment/mark` with `{label}` journals an `experiment.mark`
diagnostic (`fields.label`) and returns the label, cursor and elapsed time.
Marks split the experiment into named segments for
`analysis/analyze_motor_sessions.py` (`segments`) and
`analysis/yaw_digital_twin.py` (`--rough-mark` etc.).

Both shutdown endpoints take `{experiment_id}`. `POST /v1/experiment/prepare-stop`
latches `stopping=true`, blocking all bench-motor starts and renewals, then waits
for the controlled motor ramp-down and drive-disable write. The latch survives
request cancellation and shutdown failure; there is no resume operation.
An unconfirmed disconnected motor prevents shutdown completion. A motor backend
that has never connected does not prevent an otherwise hardware-free experiment
from stopping. Retry shutdown after restoring the connection.

The UI uses prepare-stop before waiting for rotor spin-down and applying vehicle
safe-off. `POST /v1/experiment/stop` repeats the motor shutdown check, then journals
`experiment.stopped`, then writes every journal record between the two
markers to `mavlog.json` in the experiment directory. The file includes
MAVLink rx/tx records and diagnostics. LinkHub writes a `.partial` file first
and then renames it, so a crash cannot leave a truncated file under the final
name. The file shape is
`{schema_version: 1, experiment: {id, name, description, run_id, started_at_ns,
stopped_at_ns, start_cursor, end_cursor, snapshot, telemetry_profile, clock_sync,
elapsed_ns},
records: [...], record_count}`, where `snapshot` is its status at stop, and
each record uses the same JSON encoding as `GET /v1/mavlink/messages`.
Experiment state lives in memory: restarting the service drops an active
experiment without writing `mavlog.json`. The journal still holds the records.

After stop, LinkHub downloads every onboard log that is new or has a different
size than at the start as `onboard-<id>.BIN`, through the ordinary transfer
registry (listed and cancellable at `/v1/mavlink/transfers`).
`onboard_logs.json` reports `downloading`, then `complete`, `failed` or
`skipped` with each log's size or error. Download start (when there are logs
to fetch), per-file byte progress at roughly 10% intervals, and the final
outcome are journaled as `experiment.onboard_logs`
after the experiment window. ArduPilot serves logs
only while disarmed, and a large log over a telemetry radio can take a long
time; cancel the transfer if it is not needed.

#### Artifact finalization

`experiment.rs` owns the named run, UTC/journal boundaries and lifecycle
serialization, not camera protocols or transfer behavior. Its domain owners are:

- `experiment/camera.rs`: phone registration, expected recordings, upload sessions,
  grace periods and remux/publication.
- `experiment/gopro.rs`: the host worker boundary (YAML-configured subprocess
  protocol); `experiment/gopro_camera.rs` owns the recording's serialized
  start/status/stop lifecycle.
- `experiment/snapshot.rs`: start-of-run firmware, parameter and script capture;
  `experiment/vehicle.rs` implements its vehicle-operation boundary.
- `experiment/artifacts.rs`: composition and retry dispatch of domain workers.
- `experiment/{journal,phone,gopro,onboard_logs}_task.rs`: one `ArtifactWork`
  implementation per task. `experiment/finalization.rs` owns the generic
  executor, progress/status persistence, acknowledgment, and whole-job
  cancellation; nothing outside `experiment` depends on it directly.

Before camera startup, LinkHub creates `finalization.json` in the run directory
so interrupted captures remain discoverable after a service restart. The
latest-job endpoint excludes the currently recording run. At safe stop, LinkHub
freezes the expected phone set and dispatches journal publication and independent
artifact workers against that run. States are `pending`,
`running`, `complete`, `skipped`, `failed`, and `cancelled`; every task uses the
same phase, byte-progress, error, retryability and cancellation contract. A
phone has one task covering its recording streams; it completes only once all
observed streams have `finished=true` after upload/remux. Missing final
chunks expire after the existing grace period, preserving received bytes.
An onboard inventory confirming no new logs is complete, not skipped.

The UI opens one modal during motor stop, spin-down and safe-off, then follows
these persisted outcomes. It stays open through late phone/log completion and
shows mixed success, cancellation, the filesystem destination, and a link to
the browsable saved-data directory until acknowledgment. Reload reconnects to
the latest unacknowledged job. Repeated Stop requests join the saved run;
artifact retries neither repeat vehicle disarm nor rewrite a completed journal.
Journal write retries in the same process retain their original end cursor.
If the initial save request is lost before reaching LinkHub, the UI retains
save-retry eligibility even while the journal task is still pending. Retrying
an active, stopping run rechecks motor stop under the same operation lock and
completes journal publication without repeating the client's spin-down/disarm
sequence. Reloading during shutdown instead requires an explicit physical Stop
retry when safe-off has not been confirmed by that client.
If an acknowledgment response is lost, a subsequent status response confirming
`acknowledged=true` closes the modal without another acknowledgment request.
After acknowledgment or a successful lookup confirming no pending job, idle
polling failures are logged without reopening the modal. Initial discovery
failures and status failures for a known unfinished job remain visible because
artifact completion has not been confirmed.

Cancel requests apply to the **whole** remaining finalization, not individual
rows. Already saved files stay intact. Motor shutdown and vehicle safe-off
cannot be cancelled; a journal write and owned-camera shutter stop also finish
before cancellation takes effect on uploads/downloads. Cancellation of an
onboard download propagates to the transfer registry. Failed/cancelled copies
can be retried against their recorded sources. A restart explicitly marks
interrupted tasks failed rather than claiming they continued; phone streams
cannot resume after restart, and a lost active journal window remains in its
original transport journal rather than being fabricated. Tasks skipped because
the journal save failed are treated the same way if they still hold resources:
phone tasks release them, while an owned camera becomes a retryable failure so
its normal stop runs. New runs are refused
while a prior task still holds shared phone/camera resources.
Resource ownership is explicit task state, not inferred from task IDs or phase
labels. Confirmed camera idle releases the recording resource after an optional
original download finishes, even if that copy fails, so a new start never waits
behind a long transfer; uncertain shutter cleanup remains blocking and cannot be
dismissed.

The host worker has a model-specific `Hero3Camera` adapter. Only `hero3` is
supported; other model values are rejected rather than sent HERO3 commands.
The browser never contacts the GoPro or receives its token. Recording readiness
requires verified camera status, not phone-style chunk delivery. Camera control
uses direct bounded HTTP on a trusted LAN; this legacy protocol is unencrypted.
Enablement and credentials are local YAML settings; see the
[operational configuration](../linkhub/README.md#local-yaml-configuration).

Each owned capture records its baseline and source chapters in `gopro.json`.
By default, stop finalization records source filenames only. When
`gopro.download_originals` is enabled, original MP4s (not HLS previews) are
transferred into sibling partial files, verified, then published without
replacing completed clips. Retries reuse that source set and leave camera
originals intact. Transfer verification is distinct from optional `ffprobe`
media verification. Provisioning is explicit and preserves existing profiles
unless replacement is explicitly approved. Camera/network credentials never
belong in run metadata or diagnostics.

Hardware acceptance remains opt-in: the end-to-end router-client capture,
idle confirmation, original transfer, metadata verification and physical
hotspot recovery require the actual HERO3. Mock tests do not establish camera
firmware behavior or network reachability.

#### Phone video

The [native iPhone client](../cameracapture/nativeios/README.md) uses the same
registration, preview, experiment, and ordered-upload boundaries described below.
Its local recording, HTTP LAN connection policy, foreground keep-awake behavior,
and installation instructions are owned by that module README; the browser page
remains available.

Phone browsers expose the camera only to secure contexts, so
`serve --https-port PORT` also serves the full router over HTTPS. The
self-signed certificate lives in `<data-dir>/tls/` and is regenerated only
when its host set changes, so a phone accepts the certificate warning once.
With `--listen 0.0.0.0` or `::`, the certificate covers `localhost`, `127.0.0.1`,
and `<computername>.local`, using the lowercase short OS hostname. Its identity
does not change when DHCP assigns a different LAN IP. An explicit non-loopback
`--listen IP` uses that IP instead of the computer name.
Add `--ip` to `serve` or `run_linkhub_ui.cmd` to use a numeric local IP with
wildcard listeners. LinkHub asks the OS routing table for an address in the
listener's address family, without sending packets or requiring Internet access.
The address is selected once at startup and shared by the printed HTTP/HTTPS
URLs, certificate, and camera URL/QR code; the actual bind address is unchanged.
On machines with multiple network interfaces, use an explicit `--listen IP`
to select the interface. Failure to determine an IP is reported rather than
silently switching back to a hostname.
`GET /v1/camera` returns the phone URL
`https://<advertised-host>:<https-port>/camera`, a QR code SVG (`qr_svg`), the
connected phones (`phones`), and, while an experiment runs, its
`experiment_id` and the recordings received so far (`videos`).
The QR payload is the HTTPS camera URL with an encoded `native_http` query
parameter containing `http://<advertised-host>:<http-port>/camera`. Browsers
continue using HTTPS; the native scanner extracts the separately advertised
HTTP listener address. The HTTP port is obtained from the bound listener, not
derived from the HTTPS port.

When HTTPS is off, `url` is `null` but the QR contains a direct HTTP camera URL
for the native app, with a `reason` explaining that browser capture needs HTTPS.
When `--listen` is loopback, neither a LAN URL nor QR is available. Native HTTP
capture does not require a certificate and is intended only for trusted local
Wi-Fi; see the native module's connection policy. In hostname mode, the client network must resolve the computer's
`.local` name (normally through mDNS); the certificate does not advertise a
hostname or configure DNS.
Switching between hostname and IP mode, or restarting IP mode after the selected
address changes, regenerates the certificate; clients must accept the new
certificate warning. Restart LinkHub after a LAN IP change in IP mode. The
certificate remains self-signed, not publicly trusted.

`GET /camera` serves a self-contained page (`linkhub/src/camera.html`). A
phone enables its camera once (one permission prompt; reloads reconnect
without a tap once permission is granted) and stays registered independently
of experiments. The phone page saves resolution and frame-rate selections
locally. **Auto** retains the preferred 1080p capture and browser-selected frame
rate; explicit selections request exact constraints and report unsupported
combinations. The page shows the actual capture dimensions and frame rate.
Once the camera is enabled, reported `getCapabilities()` ranges disable
out-of-range resolution and frame-rate presets; **Auto** stays available.
Ranges refresh after successful setting changes and reset if the camera is
lost. Missing ranges leave the corresponding presets available, with a notice
when no ranges can be read. In-range combinations still require exact-constraint
validation; filtering does not probe combinations or enumerate native modes.
Settings can be applied while waiting, but are locked during recording.
Each heartbeat also carries `capture` with the actual `width`, `height`,
`frame_rate`, and a JPEG preview scaled to at most 480 pixels on either axis.
While recording, it also carries the recorder's `mime_type` and
`video_bits_per_second`. The camera dialog displays its codec (when reported)
and encoder-target bits per second, not measured output bitrate. These values
are unavailable before recording starts. No bitrate override is requested;
the browser selects its default.
Only the latest thumbnail is kept in memory (maximum 128 KiB); thumbnails
are not journaled or saved with experiments. Camera status includes capture
metadata but excludes image data. `GET /v1/camera/{device}/preview` returns
`{image}` with the JPEG data URL, or `null` until a frame is available, and
disables response caching. Disconnected or timed-out phones return 404.
Clicking a camera in the LinkHub dialog opens its preview, refreshed about
every 1.5 s while the dialog is open, including outside experiments.
Every 1.5 s it posts
`POST /v1/camera/{device}/heartbeat` with `{label, recording, capture}` and receives
`{active}`, the running experiment or `null`. LinkHub lists a phone as
connected for 10 s after its last heartbeat. **Disconnect** on the phone
finishes and uploads any recording, releases the camera, and calls
`DELETE /v1/camera/{device}` to remove the registration at once. The page
then stays disconnected, even after a reload, until **Reconnect** is
tapped. When `active` appears, the page
starts a `MediaRecorder`; when it ends or changes, the page finalizes the
recording and waits for the next experiment. It prefers MP4 when the browser
supports it, allowing the browser to select its codec; otherwise it falls back
to supported WebM recording. Hardware encoding depends on the device and browser.
If neither format is supported, the phone reports the recording error. Recordings upload in 2 s chunks,
in order, to `POST /v1/experiment/{id}/video/{stream}?seq=N[&final=true]`.
Each recording uses the stream ID `<device>-<random hex>` and gets its own file,
`video-<stream>.webm` or `.mp4`, which grows in the experiment directory as
chunks arrive. LinkHub attributes a stream to the connected device ID it
extends with a hexadecimal suffix of any length, so a phone still running an
older cached camera page remains one phone task rather than a separate stream. Chunks must arrive in sequence from 0. A repeated chunk is
acknowledged without being rewritten, so phones retry safely after a lost
response. A gap returns 409 `video_out_of_order`. After stop, LinkHub keeps
accepting fragments while uploads make progress: each newly accepted,
in-sequence fragment resets the experiment's 120-second upload inactivity
timeout. The timer starts at stop; duplicate retries, rejected requests and
camera heartbeats do not reset it. There is no fixed total upload duration.
After 120 seconds without a new fragment, uploads return 409
`experiment_closed` and unfinished phone tasks report the timeout. Cancellation
still closes the affected uploads immediately. FFmpeg's separate timeout below
is unchanged.

The final chunk is acknowledged after its bytes are saved and `sync_data`
succeeds, without waiting for remux. The phone's artifact worker finalizes
completed uploads after experiment stop using **FFmpeg**, which must be
installed on LinkHub's `PATH`. This is a lossless remux (`-c copy`): WebM and
Matroska receive duration metadata and front-loaded Cues; MP4 receives a
finalized, front-loaded `moov` index (`+faststart`).
MP4 remux preserves the source timeline, normalizes its start to zero, and
reconstructs video packet durations from adjacent decode timestamps, retaining
the final packet's duration. This
avoids unsigned duration overflow at browser fragment boundaries without
re-encoding or dropping packets.
Completed files are
seekable; files still being recorded are not guaranteed seekable. Finalization
has a 120 s timeout and writes a sibling temporary file before replacing the
original. `finished` becomes true only after successful replacement, and
`bytes` then reports the finalized file size. Failure is logged by LinkHub and
reported in the phone's finalization task, preserves the uploaded original,
and leaves `finished` false. The phone does not receive a mux error as an upload
rejection. Repeated final chunks acknowledge the saved upload without appending
bytes or restarting finalization.

For MP4 uploads containing top-level `prft` producer-reference-time boxes,
LinkHub retains the exact uploaded bytes as `video-<stream>.source.mp4` before
replacing the normal filename with its indexed playback copy. This preserves
embedded UTC anchors, companion metadata and their original track/timebase;
FFmpeg remux is not assumed to preserve those boxes or identifiers. Use the
`.source.mp4` for timestamp analysis, not the normalized playback copy. Both
files occupy disk space. Preservation uses a same-directory hard link before
replacement and fails explicitly if the filesystem cannot create it; LinkHub
never reports successful finalization while silently discarding the timed
original. Native audio/NTP behavior and the companion metadata schema are
described in the [native client](../cameracapture/nativeios/README.md#ntp-and-per-frame-utc).

Per-recording streams belonging to a registered phone use `<device>-<hex-suffix>`.
Ownership accepts a nonempty hexadecimal suffix, not a fixed number of digits:
browser and native clients can use different suffix lengths. The phone's
finalization task must own those recordings rather than creating a second,
unrelated phone task and waiting for an upload under the bare device ID.

Video status advances only after each chunk is written and `sync_data`
succeeds. The UI uses that status, rather than a phone's heartbeat claim, to
verify recording before enabling arm/motor actions; see
[LinkHub UI experiments](../linkhub-ui/README.md#experiments).

The server enforces the Bluetooth bench-motor experiment interlock and stops
that motor before ending the recording. It does not enforce vehicle arming
gates, apply vehicle safe-off, or verify mechanical rotor standstill. The UI's
experiment controller owns those additional checks; see
[LinkHub UI experiments](../linkhub-ui/README.md#experiments).

## Generated protocol boundary

`linkhub-clientgen` (`linkhub/clientgen`) generates the client-facing types
directly from the vendored ArduPilot definitions, parsed with `mavlink-bindgen`'s
own parser, so there is no hand-maintained list of messages or enumeration
members:

- `linkhub_client/src/linkhub_client/generated_protocol.py`;
- `linkhub-ui/src/generated/protocol.ts`.

Regenerate them with:

```powershell
cargo run --manifest-path .\linkhub\Cargo.toml -p linkhub-clientgen
```

Rust tests fail when either checked artifact drifts from the definitions, and
they compare the declared shape of every field of every message with what the
real dialect serializes. Every message decodes to a generated dataclass whose
fields default to zero values, enumerations to generated `WireEnum`
(`StrEnum`) members whose names drop the prefix shared by every entry
(`MavCmd.COMPONENT_ARM_DISARM`), and bitmasks to `frozenset`s of members. Names
the generated enumerations do not list become pseudo-members named after the wire
name. Message classes are the PascalCase of the MAVLink name (`Statustext`,
`CommandLong`), are keyword-only in Python, and the TypeScript field interfaces
require every base field and leave extension fields optional.
Do not hand-edit the generated artifacts or duplicate these public types in
Python or TypeScript.

### MAVLink value representation

LinkHub uses the `mavlink-protocol` crate (`linkhub/mavlink-protocol`) for framing, CRC,
and message types. It is the `mavlink` crate's own recipe, `mavlink-core` plus
`mavlink-bindgen`, with the `ardupilotmega` dialect (and `mav2-message-extensions`)
generated from ArduPilot's definitions ([ArduPilot/mavlink](https://github.com/ArduPilot/mavlink),
vendored in `linkhub/mavlink-protocol/definitions` at the commit the simulated ArduPilot
release builds from), so LinkHub's message and
enumeration set matches the firmware's rather than a crates.io snapshot.
The protocol crate owns `codec`: concrete MAVLink frame encoding/decoding,
typed-message JSON conversion, and explicit JSON adapters for dialect enums and
bitmasks. Application structs use those adapters rather than directly invoking
generated Serde implementations. The async frame reader accepts a boxed
`AsyncRead + Unpin + Send` (including borrowed streams). Concrete synchronous
framing and typed-message JSON conversion entry points keep the large
generated-message parsing and serialization implementations behind the protocol
crate boundary for reuse across application-only builds. Async polling/drop glue
and message cloning can still be emitted in callers. Generated message types
remain available for constructing commands and matching responses.

LinkHub's `protocol` module (`linkhub/src/protocol/`) owns
command/acknowledgement, parameter, message-request and
message-interval transactions, MAVFTP packets and stop-and-wait/burst transfer
drivers, and DataFlash `LOG_*` listing/download reassembly and retries. Shared
transfer statistics are protocol values, not dependencies on the application
job registry. `protocol::client::new_protocol` accepts the host's
`Arc<dyn protocol::transport::Transport>` and returns
`Arc<dyn protocol::client::Protocol>`; the concrete implementation is private.
The public trait and its implementation use `#[async_trait]`, which turns their
`async fn` methods into boxed `Send` futures. Internal async helpers remain
concrete. Callers use
`.await`, with borrowed inputs and typed results/errors unchanged. Boxing allocates
per operation, not per transfer packet; the codec frame reader is not part of this
transaction API. Cloned protocol handles share command and file/log transaction
locks and MAVFTP sequence state.

The generated dialect and concrete codec remain in `mavlink-protocol`; transaction
and transfer-driver edits rebuild LinkHub without recompiling that stable crate,
provided its inputs, dependency features and build configuration are unchanged.

Single-parameter reads and writes resend the identical request at one-second
intervals when no matching `PARAM_VALUE` arrives. Retries share the caller's
original deadline; they do not extend it. A matching reply ends the transaction,
and transport, receive-stream, and decoding errors remain explicit failures
rather than triggering retries.

Parameter reads, writes, batches, and full listings may overlap: MAVLink does
not require a global parameter transaction order or an atomic multi-parameter
snapshot. Replies are matched by target system/component and normalized
parameter name, not arrival order. A write additionally requires the returned
numeric value to equal the requested value, so an old same-name value from a
concurrent read/list or another write cannot falsely confirm it. Missing or
different values remain pending and retry within the original deadline.
ArduPilot may reply with its native parameter type rather than the requested
write type; that native type is preserved without rejecting an equal value.
Conflicting concurrent writes have no promised final-value order; callers that
require an ordered sequence must await each write themselves.

Selected batch reads use `POST /v1/mavlink/parameters` with `names`,
`timeout_ms`, and `retries`; `GET` lists the full table and `PUT` writes a
batch. The selected-read implementation normalizes all names and rejects
duplicates before transmission, then pipelines requests through the shared
batch transaction. A batch is not an atomic parameter snapshot or an ordered
multi-write operation.

LinkHub remains the sole connection, transmission, and journal owner. Its adapter
supplies target selection and observed messages and performs every actual send
through the existing link/journal boundary. HTTP/CLI projections, transfer job
IDs, job spawning, cancellation integration, content retention, and user-visible
progress/diagnostic events remain application responsibilities. Protocol cleanup
(MAVFTP session termination and `LOG_REQUEST_END`) must still run on failed or
cancelled transfers; extraction must not turn cancellation into an unobserved
background operation.
Messages cross the HTTP API, the journal, and `linkhub query` in the generated
types' serde JSON form, with the message tag removed from `fields`:

- an **enumeration** is `{"type": "MAV_X_NAME"}`, for example HEARTBEAT
  `system_status` is `{"type": "MAV_STATE_ACTIVE"}`;
- a **bitmask** is a string of ` | `-joined names such as
  `"MAV_MODE_FLAG_SAFETY_ARMED | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED"`, and `""`
  when no flag is set;
- a dialect field named `type` is exposed as `mavtype`;
- plain integers, floats, text, and arrays stay JSON numbers, strings, and
  arrays, and extension fields are included.

LinkHub-owned JSON follows the same rule: link and component `base_mode` is a
bitmask string and `system_status`, `vehicle_type` and `autopilot` are
enumeration objects; command requests take `command` as an enumeration and
return `command` and `result` as enumerations; parameter `type` is an
enumeration; capability `capabilities` is a bitmask string. Requests that
build a message (`POST /v1/mavlink/messages`) take `fields` in this form, and a
numeric enumeration value or a missing non-extension field is rejected.

### Parameter values

Selected-name reads use `POST /v1/mavlink/parameters` with
`{"names":["SERVO9_MIN","SERVO9_MAX"],"timeout_ms":15000,"retries":2}`.
The response is `{"parameters":[...]}`, using the same typed parameter records
as single reads, including `name`, `value`, `type`, `index`, `count`, and
`after_cursor`. Results preserve requested order; names are trimmed/uppercased
and validated before any request is sent. Duplicate normalized names are
rejected. An empty selection returns an empty result without MAVLink traffic.

Batch reads and writes share the parameter-operation lock with single and
full-list operations. Each batch subscribes before sending, pipelines the
pending requests without waiting for individual replies, and matches replies
by name plus target system/component. Retry rounds resend only missing names.
`retries` is the maximum additional rounds, not retries per individual HTTP
request. One timeout budget covers lock acquisition, sending, reply collection,
and retries; the remaining budget is divided among the remaining rounds.
Only complete batches succeed. A missing reply causes the standard timeout
error, not a success-shaped partial response. Batch writes are not atomic:
earlier writes may already have applied if the operation fails.

The protocol API represents ArduPilot parameters as
`client::ParameterValue::{Int8(i8), Int16(i16), Int32(i32), Real32(f32)}`.
Settings and results carry that value rather than a separate numeric value and
independently selectable type. The wire type is derived from the enum.
The enum describes the logical value, not its transport.
`encode_classic`/`decode_classic` implement the float-based message path;
its precision restrictions do not limit the values the enum or HTTP JSON can
represent. Packed-file encoding can use the same enum without those conversions.
HTTP JSON remains flat: `"value": -42, "type": {"type": "MAV_PARAM_TYPE_INT16"}`.
Integer values serialize as JSON integers. A missing write type defaults to
`REAL32`; explicit integer types require integral, in-range values.
Non-finite values, unsupported types and overflowing `REAL32` inputs are errors.

The pinned Copter-4.7.1 flight-controller parameter server implements classic
`PARAM_REQUEST_READ`, `PARAM_REQUEST_LIST`, `PARAM_SET` and `PARAM_VALUE`, not
`PARAM_EXT_*`. Its scalar types are the four above, and it numerically converts
integers to/from the classic float field rather than using bytewise encoding.
See upstream [parameter dispatch](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/GCS_MAVLink/GCS_Common.cpp#L4368),
[writes](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/GCS_MAVLink/GCS_Param.cpp#L265)
and [scalar types](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Param/AP_Param.h#L187).
LinkHub rejects integer writes that cannot be represented exactly as `f32`
instead of silently changing the requested value. Integer replies must be
integral and in range; their original precision cannot be recovered if the
vehicle already rounded it during transmission. These transaction APIs do not
claim general MAVLink bytewise or extended-parameter support; raw message
construction and journal access remain available separately.

ArduPilot also provides a lossless alternative over MAVFTP: its virtual
`@PARAM/param.pck` filesystem packs the native scalar bytes for reads and accepts
packed parameter uploads. In Copter-4.7.1,
[the packer copies native value bytes](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Filesystem/AP_Filesystem_Param.cpp#L246),
and [uploads explicitly preserve all Int32 bits](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Filesystem/AP_Filesystem_Param.cpp#L607)
when the uploaded and destination types both match Int32. This is a distinct
ArduPilot-specific packed-file protocol, not `PARAM_EXT_*` or bytewise classic
parameter encoding. The typed parameter transaction API uses classic
messages; the only packed-file use is the read-only experiment snapshot
(`linkhub::protocol::client::decode_param_pack`). ArduPilot reports the virtual
file's size as an estimate (`count × 12` bytes), so MAVFTP reads of `@` paths
end at the first short chunk, or where a burst returns end-of-file before any
data, and skip the CRC check.

The dialect cannot represent an enumeration value outside it. A frame
that passes its CRC but does not decode as a typed message (for example an
unknown enum value) is dropped without ending the link; the first drop per
message ID is logged. Corrupt frames are skipped while `mavlink-core`
resynchronizes the byte stream. Keeping the dialect in step with the pinned
ArduPilot release is enforced by tests and described in
[protocol README](../linkhub/mavlink-protocol/README.md). All dialect-defined
message names are valid for message operations and query filters; unknown names
are rejected.

## Message-rate policy and bandwidth

**Current implementation:** clients configure explicit message intervals through
LinkHub's message-rate API. LinkHub measures `rx_bps` and `tx_bps` in the link
task with 1-second samples and a 3-second moving average. Rates are null while
disconnected and until the first sample after reconnect.

The browser's telemetry profiles (`linkhub-ui/src/telemetry-profiles.json`)
pick message rates by connection type and baud. They are ordinary rate requests
from the client; LinkHub itself does not adapt rates.

**Proposed, not implemented in LinkHub:** transport-owned bandwidth profiles,
priority tiers, rate leases, and adaptive shedding.

## Journal query

For a running LinkHub, prefer the live HTTP range query on
`GET /v1/mavlink/messages`; `linkhub query` is the offline reader for
immutable `.lhc` chunks. It cannot see records still in a running service's
in-memory chunk: call `POST /v1/journal/flush` first. A graceful shutdown also
flushes; a killed process can lose that unflushed tail.

The query CLI accepts a journal directory, its parent run directory, or a data
directory containing exactly one run. Parent options `--after <sequence>` and
`--through <sequence>` bound the slice in journal-sequence space.

Subcommands are `types`, `show`, `count`, `stats`, `armed`, `statustext`,
`nvf`, `param`, and `diagnostics`.

- `show`, `count`, and `stats` support message-type, RX/TX, relative-ingest
  time, exact field (`--eq`), and case-insensitive content (`--contains`)
  filters.
- `show --json` emits decoded MAVLink JSON Lines with journal sequence, host
  ingest time, and LinkHub simulation-clock metadata; this is the intended
  composition boundary for PowerShell or `jq`.
- `statustext` reassembles ArduPilot's multi-chunk messages before printing.
- `diagnostics` queries structured LinkHub diagnostic events by source, event,
  level, or content.

Invocation examples and per-subcommand flags live in
[linkhub/README.md](../linkhub/README.md).
