# calibrate — Hardware Calibration Tool

`calibrate` is an HTTP-only client of LinkHub. LinkHub owns the Pixhawk
serial/UDP connection, MAVLink parsing and transmission, journaling, stateful
MAVLink transactions, DataFlash transfer, MAVFTP, and the optional Bluetooth
rotor-motor link. `calibrate` owns operator workflows and RAWES-specific bench
sequencing on top of that API.

This document owns calibration commands and operator workflows. Current
arm/disarm, passive-startup, and safe-off policy is owned by
[arming.md](arming.md). LinkHub transport, journal, and HTTP contract are owned
by [linkhub.md](linkhub.md). The repository ownership map lives at
[README.md#documentation-map](../README.md#documentation-map). Historical hardware
investigations are preserved in [HARDWARE_STARTUP.md](../HARDWARE_STARTUP.md);
they are diagnostic context, not current operating instructions.

## Offline yaw analysis of motor-session exports

Analyze saved LinkHub experiments without connecting to hardware:

```powershell
uv run python -m analysis.analyze_motor_sessions simulation\logs\linkhub\experiments
```

The input can also be one experiment directory or its `mavlog.json`, a
motor-session export, or an export directory containing `index.json`. The utility
writes `yaw_analysis.json` beside the input (`--output` overrides this) and prints
one summary per session. Experiment record counts and journal cursor continuity
are checked before reporting results.
`--rate-band-deg-s` sets the tracking-error band (default 5 degrees/s).

Reports include yaw PID tracking error, P/I/D/FF effort, trim/applied-output
statistics, SERVO9 PWM smoothness, and first/last-quarter comparisons within
each sufficiently long armed mode/clock block. Fixed 10-second windows report
the same armed signals alongside motor RPM; recorded Bluetooth motor command
events provide context but do not prove the actual motor speed. Short or sparse
windows and motor-speed changes are not steady-state comparisons. Rates from `PID_TUNING` are
radians/s internally and reported as degrees/s; normalized throttle is reported
in percentage points. Analysis weights 100 ms receive-time bins equally; RMS
uses within-bin mean squares so fast opposite errors cannot cancel. Smoothness
uses bin means;
slew/variation metrics never bridge missing bins or mode/arming/clock changes.
Raw peaks remain available. No servo calibration or observer gain is assumed.
The reported trim-plus-PID sum is only a partial sum of telemetry fields, not
an actuator command: derivative feedforward, feedforward scaling, mixer
offsets/gates and actuator mapping are not reconstructed. A recent Lua
diagnostic frame does not prove its persisted values were updated recently.

Only the ArduPilot vehicle identity's heartbeats determine armed state; bridge
heartbeats cannot disarm the analysis. Unknown/stale heartbeat state, missing
diagnostic mask bits, stale trim, and short captures are reported rather than
replaced with zero. Experiments without a vehicle heartbeat have unavailable
control metrics rather than being mistaken for a disarmed vehicle. Early/late comparisons describe observed behavior, not a
causal proof of trim effectiveness: RPM, load, targets and PID settings can
change. See the [trim observer owner](flight_stack.md#52-yaw-actuator-boundary-and-trim-observer)
for the control law.

## Connection

```bash
python -m calibrate
python -m calibrate <verb> [args]
```

Top-level options are:

```text
--server URL
--connection COMx
--baud N
--motor-name-prefix PREFIX
--force | -f
```

When the default local endpoint (`http://127.0.0.1:8999`) is not running,
`calibrate` can start the release LinkHub binary automatically. With the default
`auto` connection, LinkHub performs serial discovery and heartbeat confirmation;
a serial `--connection` or `--baud` restricts the scan. Explicit network
connections select the corresponding transport. `--server` points to an
already-running LinkHub instance.

Calibration stops only a LinkHub process it started, using a graceful signal so
transport cleanup can finish; failed or forced shutdown is reported explicitly.
Exclusive DroneBridge UDP cleanup is configured through LinkHub's inherited
`LINKHUB_DRONEBRIDGE_URL` environment variable; its behavior and limitations are
owned by [LinkHub lifecycle semantics](linkhub.md#exclusive-dronebridge-udp-lifecycle).

Per [arming.md](arming.md), the first hardware operation in a session should
omit `--connection` and `--baud` so LinkHub can auto-detect the live Pixhawk
connection. Reuse the detected link only for later commands in that same
session.

LinkHub reports readiness after the first heartbeat. The main service and
vehicle-status endpoints used by calibration are:

- `GET /v1/status`
- `GET /v1/mavlink/status`
- `GET /v1/mavlink/messages`
- `POST /v1/mavlink/commands`
- `GET|PUT /v1/mavlink/parameters`
- `GET|PUT /v1/mavlink/parameters/{name}`
- `GET|PUT|DELETE /v1/mavlink/files`
- `POST /v1/mavlink/directories`
- `GET /v1/mavlink/logs`
- `POST|GET|DELETE /v1/mavlink/transfers[/{id}[/content]]` (file and log downloads)
- `GET /v1/motor`, `PUT /v1/motor`, `POST /v1/motor/stop`
  (automatic connection and control-session safety: [motor semantics](linkhub.md#bluetooth-bench-motor))
  when the optional Bluetooth motor backend is enabled

MAVLink enumerations and bitmasks are named values on LinkHub's wire, not
numbers. `calibrate` uses the typed `linkhub_client.messages` members
(`MavCmd`, `MavResult`, `MavModeFlag`, `MavState`, ...) and tests flags with
`flag in message.base_mode` rather than bit masks. Rejected arm/disarm commands
print the result name (for example `MAV_RESULT_FAILED`).

The hardware-focused environment is intentionally lightweight, so:

```bash
uv run python -m calibrate --help
```

starts quickly. Install the optional simulation environment only when needed:

```bash
uv sync --dev --extra simulation
```

Hardware configuration reads parameter files through the dependency-free
loader in `groundstation/parameter_files.py`; it does not import simulation
parameter factories, ArduLoop, or SciPy. Simulation uses the same parser with
its own default file chain.

The workstation uses `UV_NO_SYNC=1`, so `uv run` does not re-sync
automatically; run `uv sync` explicitly when dependencies change.

`--force` / `-f` skips interactive confirmation prompts. It does **not** weaken
cleanup: every exit path still goes through the canonical safe-off flow owned by
[arming.md](arming.md).

The [flight-stack wire contract](flight_stack.md#command-setpoint-and-telemetry-roles)
distinguishes acknowledged entry/capture commands from named-value setpoints.
Using `ENTER_GUIDED` / `ENTER_PASSIVE` does not replace the live thrust,
offset, or manual-input messages.

---

## Output channel mapping

| Output | Component | SERVO function |
|---|---|---|
| 1 | S1 — right-rear swashplate servo | 33 (`Motor1`) |
| 2 | S2 — left-rear swashplate servo | 34 (`Motor2`) |
| 3 | S3 — front/elevator swashplate servo | 35 (`Motor3`) |
| 9 | GB4008 anti-rotation motor (AUX 1) | 36 (`Motor4`) |

The physical layout is HR3-120. ArduPilot has no separate HR3 selector:
`H_SW_TYPE=3` selects H3-120, while `SERVO1/2/3_REVERSED=1` and
`H_SW_COL_DIR=1` implement the front-elevator arrangement. The Pixhawk arrow
and vehicle +X both point toward the centre of gravity (`AHRS_ORIENTATION=0`).
Hardware overrides live in
[`hardware/rawes_hardware_defaults.parm`](../hardware/rawes_hardware_defaults.parm).

Swashplate PWM uses a nominal 1000 µs (min) … 1500 µs (mixer reference) …
2000 µs (max) range; actual neutral outputs depend on the servo trims.
ArduPilot's heli mixer overwrites `SERVOn_MIN/MAX` on every output tick. Use
`swash range <min_us> <max_us>` to write `H_COL_MIN/H_COL_MAX`, which is the
actual travel limiter the heli mixer respects.

Motor PWM range is 1000 µs (off) … 2000 µs (full throttle). `SERVO9_MIN/MAX`
limits that output.

For the current hardware-specific swash trims, collective limits, and cyclic
limit, read
[`hardware/rawes_hardware_defaults.parm`](../hardware/rawes_hardware_defaults.parm)
rather than copying those values into workflow notes.

---

## CLI shape

```text
python -m calibrate [--server URL] [--connection COMx] [--baud N] [--force] <verb> [args...]
```

Two verbs are long-running and always write a CSV under
`simulation/logs/calibrate/`:

- `run`
- `watch`

Everything else is one-shot.

## `run <name>`

```text
run <name> [--duration N] [--force]
```

`run` selects a Lua mode, performs the required startup sequence, arms through
MAVLink, streams observation rows to console and CSV, and always exits through
canonical safe-off. ESC or Ctrl-C aborts cleanly. Without `--duration`, the run
is unbounded.

### Run modes

| CLI mode | `RAWES_MODE` used by calibrate | Notes |
|---|---:|---|
| `none` | 0 | Armed-but-quiet bench mode |
| `acro-manual` | 2 | ACRO flybar passthrough from normalized RAWES controls |
| `passive` | 3 | Passive hold entered through `ENTER_GUIDED` (31010) then `ENTER_PASSIVE` (31011) |
| `steady` | 1 | Steady flight / altitude-hold behavior |
| `pumping` | 1 | Ground-side pumping schedule; Lua still runs steady mode |
| `landing` | 4 | Reserved |

`rawes.lua` also defines `RAWES_MODE=5` (`takeoff`), but calibrate does not
expose a `run takeoff` CLI mode.
It also does not expose mode-6 `run collective`: that disarmed setup command
belongs to the shared Node CLI/browser controller (`rawes run collective`),
documented in the [UI README](../linkhub-ui/README.md#node-cli).

### Common options

- `--duration N` — bounded run duration in seconds.
- `--force` — bypass ArduPilot pre-arm checks for a secured bench. Startup,
  disarm, and safe-off behavior are unchanged.

`--duration` bounds the observation phase, not total startup/cleanup wall time.
Blocking HTTP operations can delay both observation and safe-off; it is not an
independent vehicle-side armed watchdog. Cleanup requirements are owned by
[arming.md](arming.md#ground-side-arm-and-disarm).

### Passive-only options

| Option | Meaning |
|---|---|
| `--trim thr=V` | Seed `RAWES_THR` in thrust space `[0,1]` before arming |
| `--roll DEG` / `--pitch DEG` / `--yaw DEG` | Initial passive offsets relative to the Lua-captured anchor |
| `--protocol-debug` | Text-only passive protocol trace |
| `--auto-sequence` | Automatic bounded passive exercise |
| `--step-hold S` | Dwell per `--auto-sequence` step |
| `--settle-rate-deg-s N` | Maximum body rate allowed during passive qualification |
| `--settle-time S` | Continuous quiet interval required before passive capture |
| `--settle-timeout S` | Maximum time to wait for passive qualification |
| `--rotor-motor` | Connect the external Bluetooth rotor motor |
| `--rotor-speed N` | Initial external rotor-drive speed `0..100` |
| `--rotor-direction cw|ccw` | External rotor-drive direction |

Only `thr` is accepted in `--trim`; invalid keys are rejected.

For passive runs, `calibrate` also ensures `GUID_OPTIONS` bit 3 is enabled so
GUIDED attitude targets use thrust semantics rather than climb-rate semantics.

Current passive startup sequencing, landed-state handling, and safe-off policy
are owned by [arming.md](arming.md). The CLI-specific passive wire contract is
owned by [flight_stack.md](flight_stack.md).

Examples:

```bash
# Bench check: hold IC swashplate, observer active, 30 s
python -m calibrate --server http://127.0.0.1:8999 run passive --duration 30 --force --trim thr=0.342

# Steady-flight bench run (ESC to stop)
python -m calibrate --server http://127.0.0.1:8999 run steady

# Passive run with initial offsets relative to the captured anchor
python -m calibrate --server http://127.0.0.1:8999 run passive --duration 20 --trim thr=0.342 --roll 3 --pitch -25

# Passive protocol trace with the external Bluetooth rotor motor
python -m calibrate --server http://127.0.0.1:8999 run passive --rotor-motor --rotor-speed 10 --rotor-direction cw --protocol-debug
```

During `run passive --rotor-motor`, keyboard controls are:

- `m` — start/stop the external rotor motor
- `[` / `]` — decrease/increase speed by 5 percentage points
- `0` — emergency stop

Every exit path sends the safe-stop command before disconnecting Bluetooth and
performing the normal vehicle shutdown.

For standalone graphical motor control, use the
[LinkHub UI motor panel](../linkhub-ui/README.md#bluetooth-motor-panel).

## `watch <stream> [--duration N]`

`watch` is read-only. It never arms and never changes vehicle state. Default
duration is 10 s.

| Stream | Telemetry consumed | CSV columns |
|---|---|---|
| `servos` | `SERVO_OUTPUT_RAW` (requested through the RC stream) | `t_s`, `s1_us` … `s8_us` |
| `esc` | `ESC_TELEMETRY_*` | `t_s`, `erpm`, `mech_rpm`, `rotor_rpm`, `voltage_v`, `current_a`, `temp_c` |
| `text` | `STATUSTEXT` | `t_s`, `severity` (MAVLink name, e.g. `MAV_SEVERITY_INFO`), `text` |
| `attitude` | `ATTITUDE` | `t_s`, roll/pitch/yaw + body rates |
| `power` | `BATTERY_STATUS`, `SYS_STATUS` | `t_s`, `vbat_v`, `current_a`, `power_w` |

ArduPilot's ESC telemetry reports motor mechanical RPM after its pole-count
conversion. `erpm` is calculated from that reported value and the configured
pole count (or the default if unavailable); `rotor_rpm` is an estimate using
the assumed gear ratio, not an independent rotor-speed measurement. See
[hardware.md](hardware.md#yaw-motor-and-dshot-telemetry).

`watch servos` records outputs 1–8 only. For output 9 or full journal evidence,
use `status` or the LinkHub journal.

Examples:

```bash
python -m calibrate --server http://127.0.0.1:8999 watch servos --duration 15
python -m calibrate --server http://127.0.0.1:8999 watch attitude --duration 60
python -m calibrate --server http://127.0.0.1:8999 watch text
```

---

## One-shot verbs

### `status`

Print a live snapshot of:

- heartbeat-derived armed state, flight mode, and system status name,
- battery state,
- EKF status (named `EKF_*` flags),
- active `SERVO_OUTPUT_RAW` channels,
- key RAWES / motor-path / yaw-control parameters,
- `[DIFF]` markers against the shared parameter defaults.

### `set <name> <value>` / `get <name> [<name> ...]`

Read or write ArduPilot parameters. `get` accepts multiple names so one
connection can fetch a whole diagnostic group.

```bash
python -m calibrate --server http://127.0.0.1:8999 set H_COL_MAX 1700
python -m calibrate --server http://127.0.0.1:8999 get RAWES_MODE H_SV_MAN H_FLYBAR_MODE
```

### `config check [--all]` / `config fix [--all]`

Compare the live FC parameters against the canonical defaults loaded from:

- `tests/sitl/copter-heli.parm`
- `tests/sitl/rawes_common_defaults.parm`
- `hardware/rawes_hardware_defaults.parm`

Default scope is the RAWES common and hardware overrides. `--all` also includes
the full `copter-heli.parm` baseline.

- `config check` previews differences.
- `config fix` writes the differences through LinkHub's batch parameter API and
  then verifies them.

### `swash`

```text
swash <coll%> [lon%] [lat%]
swash range <min_us> <max_us>
swash neutral [n]
swash info
swash fit-range <min_us> <max_us> --cyclic N --allow-full-range
swash test [--duration N] --allow-full-range
swash test off
```

`swash` is for disarmed swash geometry checks and travel fitting. `swash test`
is the native `H_SV_MAN=5` oscillation path. Full-envelope oscillation requires
disconnected servos and explicit `--allow-full-range`.

The browser also provides a manual collective/cyclic calibration panel with
limit editing, live PWM readback, and a bounded cyclic-circle sweep. See the
[UI usage](../linkhub-ui/README.md#swash-calibration-panel) and
[setup safety contract](arming.md#disarmed-collective-setup); it does not use the
native full-envelope oscillation command above.

### `servo`

```text
servo <ch> <pwm>
servo mode <name|0..5> [--duration N] [--allow-full-range]
servo sweep [--duration N]
servo hold <ch> <pwm> [--duration N]
```

Native mode names are:

- `automated` (0)
- `passthrough` (1)
- `max` (2)
- `zero` (3)
- `min` (4)
- `oscillate` (5)

Swash-channel raw commands temporarily disconnect the swash output functions and
restore them afterward. All servo setup commands require a disarmed vehicle.

### `motor <pwm_us> [--duration N]` / `motor off`

Drive the yaw-motor output through `MAV_CMD_DO_MOTOR_TEST` after arming. The
value is **PWM microseconds**, not a percentage. It must lie within the live
`SERVO9_MIN..SERVO9_MAX` range; commands above 5% of the configured span prompt
unless `--force` is set.

```bash
python -m calibrate --server http://127.0.0.1:8999 motor 1050 --duration 5
python -m calibrate --server http://127.0.0.1:8999 motor off
```

### `arm [--duration N] [--force]`

Arm for a bounded interval (default 5 s), then disarm and restore safe-off.
`--force` uses ArduPilot's force-arm magic value and explicitly bypasses pre-arm
checks.

### `disarm` / `reboot`

- `disarm` requests normal MAVLink disarm, falls back to forced disarm if the
  vehicle rejects a normal disarm from an active flight state, and then applies
  the canonical safe-off invariant owned by [arming.md](arming.md).
- `reboot` sends `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`.

### `battery monitor off|on [type]`

Disable battery monitoring for USB-only bench work with `battery monitor off`.
Restore it with `battery monitor on`; the default type is `4` (analog voltage
and current). ArduPilot marks `BATT_MONITOR` reboot-required, so the command
reports that a reboot is needed but does not reboot automatically.

### `script upload <file>` / `script list` / `script remove <name>`

Upload, list, or remove Lua scripts under `/APM/scripts`. `upload` first lists
`/APM` and creates `scripts` only when it is confirmed absent. An existing
directory is reused; a file at that path or a failed listing aborts the upload.
This avoids Copter 4.7.1's intermittent `FailErrno`/errno-0 response when
creating an existing directory without treating unspecified filesystem errors
as success.

The file is uploaded through LinkHub's CRC-verified MAVFTP transfer jobs.
The CLI then sends `MAV_CMD_SCRIPTING` with
`SCRIPTING_CMD_STOP_AND_RESTART` (`param1=3`), leaving `SCR_ENABLE` unchanged.
Restart requires a disarmed vehicle, `SCR_ENABLE=1`, and `RAWES_MODE=0`;
run `disarm` before uploading. After command acceptance, it waits up to ten
seconds for fresh, ordered `Scripting: restarted`, `RAWES: loaded`, and
disarmed mode-0 status messages. Reads start at the pre-command journal
cursor and abort if the connection generation changes. Only these observed
events produce the restart-success message; an acknowledgement alone is
insufficient.

The explicit command reloads Lua without rebooting the flight controller.
It cannot start a scripting thread that was never initialized: if scripting
was disabled at boot or its thread failed to start, enable it and reboot.
Missing restart/load/status evidence is an error, not a successful reload or
a reason to fall back silently to parameter toggling. The full deployment
reboot, reconnection, and safe-off checks below remain required before arming.

File-operation failures, restart failures, missing local files, and invalid
script-command arguments report `[FAIL]` and produce exit code 1 in one-shot
CLI use. In the interactive REPL, failures are reported without ending the
session.
If an error follows `[OK] Uploaded`, the remote file has been transferred,
but reload verification has not succeeded; this does not roll back the file.
Keep the vehicle disarmed and resolve the failure or reboot before use.

Use `script upload` over a confirmed TCP connection to the flight controller
or its high-speed network bridge, or over positively verified native Pixhawk
USB. Do not upload through the 57600-baud SiK/telemetry radio, even when it is
tunneled over TCP. For automatic deployment, run the focused Lua/control tests
first, verify the remote script size after upload, then reboot, reconnect, and
restore canonical safe-off before any armed test.

### `logs list` / `logs fetch [--id N] [--dir D]`

LinkHub owns the full DataFlash transaction (`LOG_ENTRY`, chunk requests,
reassembly, retries, timeouts, `LOG_REQUEST_END`). `logs fetch` downloads the
latest log by default, or the selected `--id`, to
`simulation/logs/calibrate/` unless `--dir` is supplied.

---

## Logging and evidence

Every `run` and `watch` session writes a CSV under
`simulation/logs/calibrate/`. The header records the verb, mode/stream,
duration, timestamps, selected passive options, and the LinkHub start cursor.
At exit, calibration prints the corresponding LinkHub cursor range.

Calibration does **not** mirror MAVLink traffic into a local JSONL queue. The
LinkHub journal is the authoritative transport record. Use `linkhub query` over
that cursor range for RX/TX evidence, sparse message extraction, and diagnostics.
See [linkhub.md](linkhub.md) for journal semantics and query examples.

`run` additionally records the passive-handoff and controller evidence it needs:

- RAWES diagnostic values decoded from `DEBUG_FLOAT_ARRAY` (`YFF_*`,
  `OL_*`, etc.),
- `ATTITUDE_TARGET` and `PID_TUNING` when ArduPilot emits them (`PID_TUNING`
  needs the axis enabled in `GCS_PID_MASK`, which the hardware defaults set to
  yaw only (4), plus a message-interval request that the shared observation loop
  makes at 4 Hz),
- actual and target attitude quaternions,
- quaternion error metrics.

For passive runs, `ATTITUDE_QUATERNION` and `ATTITUDE_TARGET` are requested
explicitly with `MAV_CMD_SET_MESSAGE_INTERVAL`; they are not assumed to arrive
via stream groups.

## Passive interactive controls

For `run passive`, the operator-facing controls are:

- Left/Right — relative roll ±5°
- Up/Down — relative pitch ±5°
- `,` / `.` — relative yaw ∓/±5°
- `-` / `=` — held thrust ∓/±0.05 within `[0,1]`
- Space — recapture the current onboard AHRS attitude and clear relative
  roll/pitch/yaw offsets (not a return to the original anchor)
- ESC — exit and restore safe-off

`--protocol-debug` suppresses the 3D view and prints the live protocol trace.
`--auto-sequence` performs a bounded passive exercise automatically.

## Agent and automation access

Agents and automation talk to LinkHub's HTTP API directly. Generic transport
state lives under `/v1/mavlink`; RAWES-specific startup sequencing and safe-off
policy remain in the calibration client.

## Choosing what to run

1. Start with auto-detection and the read-only `status` and `config check`.
2. Run only the operation you need (config write, travel change, motor test,
   script deployment, or passive startup) — these are not a fixed checklist.
3. Meet the [arming and setup prerequisites](arming.md) first.

After uploading a script: check the remote file size, reboot, reconnect, and
restore safe-off before any armed run. A file listing or `SCR_ENABLE` toggle
does not prove the new script is running.
