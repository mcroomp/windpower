# LinkHub UI

The LinkHub UI is a static TypeScript/Three.js browser client that talks to
LinkHub over its HTTP API.
Parameter methods preserve the flat numeric `value` and MAVLink `type` JSON;
JavaScript numbers represent all supported Int32 values exactly. Classic
MAVLink encoding limits still apply at the vehicle boundary; see
[Parameter values](../design/linkhub.md#parameter-values).

## Compact and expanded panels

Motor, Swash, Yaw, Wobble, and CSVs always have a one-line summary below the
scene. Click a panel's name to expand its details; several panels can be
expanded together. Collapsing details does not stop acquisition, clear history,
or relinquish control. The motor's speed slider and **Start**/**Stop** controls
and Swash's **Stop / safe-off** remain in their summary rows.
Compact cyclic, collective, and target-error indicators sit above the terminal,
outside the 3D viewport, and continue updating from live telemetry.
The scene's text overlay keeps only arming/mode, attitude, and motor/rotor RPM;
swash, servo, and yaw-control details remain in their dedicated panels.

The blue hub rotates with the rotor. The red checkerboard instrument bay carries
the flight controller, sensors and counter-rotation motor. The motor turns the
bay relative to the spinning hub to hold a steady world heading.

The 3D rotor retains RPM-driven spin. Each blade separately feathers about its
spanwise axis using live S1/S2/S3 collective and cyclic travel, sampled at its
current azimuth relative to the stationary swashplate. A two-line cross centered
at each blade tip rotates with its pitch to make feathering easier to see.
The hub and supports do not tilt with the swash commands; vehicle attitude still
follows its quaternion. Blade pitch uses calibrated servo decoding, distinct from
the compact widgets' normalized travel; see [Blade collective and cyclic](#blade-collective-and-cyclic).
The camera automatically centers and fits the full swept rotor, including tip crosses, to the viewport,
with 2% clearance at each edge. It refits on resize and attitude/position changes;
using the swept envelope avoids zoom pulsing as the blades spin.

## CSVs pane

The **CSVs** summary shows the latest raw **A1, A2, B1** values from the current file's recent
readings (B2 has no gauge connected, so its rows are ignored by the pane but
still journaled) and a live count of newly accepted CSV rows since LinkHub started.
Expand it for graphs, its filename, host receive time, and detailed readings.
During an experiment, or after **Zero gauges**, the table also shows each input's zeroed ADC counts.
Headers, duplicate retries, and rejected rows do not increase the count; it
continues across CSV files and resets on service restart. Other mapped CSV fields
are not displayed. The values and count refresh once per second, including
while compact. With no feed the summary explicitly reports its waiting/unavailable state.
Polling is independent of MAVLink,
so no vehicle heartbeat is needed. Old values retain their receive time; network
errors are displayed explicitly, not presented as fresh readings.
The offline demo has no CSV feed; synthetic gauges are not implemented.

Each input has its own graph, with ADC counts in a distinct color and a matching
dashed **trailing 1-second arithmetic mean**. Each y-axis uses symmetric limits
at **± the nearest-rank 95th percentile of that input's visible absolute
readings**, with magnitude-appropriate ticks. A channel with only a mean visible
uses those mean values for its limit. Small signals remain visible beside
channels with much larger magnitudes, without occasional extreme spikes
stretching the axis. The axis is not rounded or padded beyond this limit.
An all-zero percentile uses ±1 ADC count to avoid a zero-height axis.
The chart reports its `P95` limit and clipped-reading count. Readings or means
outside the range have larger square markers at the corresponding chart edge
and break the drawn curve; underlying readings, means and recordings remain
unchanged. Scaling always includes zero, including outside an experiment.
It splits the firmware's one-reading-per-row `input`/`raw` CSV mapping into
independent traces; alternating inputs are not treated as zeros or as gaps
in another input's curve. There is no force conversion or gain normalization.
The legend wraps to fit narrower panes. The inclusive window is
`[sample time − 1 s, sample time]`;
irregular spacing is supported without assuming a sample rate. The x-axis is
elapsed estimated acquisition time, reconstructed by LinkHub from the relative
device clock and periodic batch receipts, not a synchronized ESP wall clock.
Host receipt time remains separate in the header.

At each experiment start, each input's arithmetic mean of readings journaled
during the first five seconds becomes its zero. **Keep the gauges unloaded
during those five seconds.** This uses LinkHub ingest time in the half-open
window `[started_at_ns, started_at_ns + 5 seconds)`, after the experiment's
start cursor, not the ESP's absolute clock or estimated acquisition timestamps.
The offset is fixed for the rest of that experiment and subtracted from both
the plotted readings and their one-second means. Original CSV values and
journal/experiment recordings are never modified; there is still no force
conversion or gain normalization. Keep gains unchanged within an experiment.

The pane shows calibration progress and does not plot uncalibrated values as
zeroed readings. Inputs with no finite readings in the calibration window show
**no baseline samples**, not an invented zero. Baselines are read from the
experiment's original journal window even when the browser opens more than five
minutes later. They survive graph-history pruning and file/clock-epoch changes,
and reset for a new experiment or source/service restart. During an experiment,
only rows after its start cursor are plotted, so a UTC correction between
experiments cannot mix older rows into the new calibration. The window follows
LinkHub's experiment time rather than the browser wall clock.

Outside an active experiment, the pane displays raw counts until you press
**Zero gauges**. That immediately averages each input's retained samples that
LinkHub received in the five seconds ending at the newest receipt, without
waiting for new data or using the browser clock, and subtracts the result from
the table and graphs. The averaging window is inclusive at both ends. Inputs
with no readings in that window show **no baseline samples**. The zero is
display-only: recordings are untouched. It lasts until **Clear zero**, an
experiment start (the button is hidden while the experiment's own first-five-
second zero applies), or a source/service restart. With no CSV samples
retained, the button is disabled. If it is pressed anyway, it reports an error.

The chart shows a rolling five minutes of samples for the current source, even
when uploads pause. It reads recent `csv.sample` diagnostics, not the five-row
status preview, with an extra second for smoothing at the left edge. The full
journal and cumulative row count are unchanged. Cursor pages, including empty advancing
pages, are consumed up to each poll's snapshot tail (at most 32 pages per poll,
shared between calibration recovery and chart history).
Every fetched chart batch redraws immediately, without replay or animation; the next
poll resumes any backlog. The chart retains at most 10,000 samples. Files and
clock epochs have separate curves and averaging windows; out-of-order samples
are sorted within their segment. Old samples without acquisition metadata are
explicitly marked **timing unavailable** and excluded from plots and averages,
never silently assigned host receipt times. Restart/source changes clear history.
Journal errors retain already plotted data with an explicit error.

Enable the receiver with YAML `csv_map` or `--csv-map`; see
[CSV ingestion and the ESP32 example](../linkhub/README.md#generic-csv-ingestion).

## Build and launch

### Yaw PID controls

The Yaw pane has a vertical gain panel to the left of the graph. Its +/-
buttons change `ATC_RAT_YAW_P` and `ATC_RAT_YAW_I` by 0.01 and
`ATC_RAT_YAW_D` by 0.001, with a floor of zero. Changes apply immediately
to the vehicle through LinkHub; they do not arm or change modes. Each click
reads the current vehicle value before writing and verifies the returned value.
Controls are disabled during requests. Gains load at UI startup and reconnect;
**Refresh gains** reloads them after external edits or an error. Errors are
shown in the panel and terminal, and unconfirmed values are cleared.
The interactive demo applies gain writes to its synthetic yaw model; recorded
replay rejects gain writes as read-only.

PID, RPM and ESC curves use each frame's LinkHub receipt timestamp, independently
of browser polling batches. Receipt times are not redistributed onto a fitted
sample grid, so real arrival bursts and gaps remain visible. Vehicle-stamped
streams retain vehicle-clock alignment. Receipt is not generation time:
transport buffering and latency still limit cross-stream timing precision.

### Standalone offline demo / GitHub Pages

The demo is the **full normal UI**, with the same HTML, styling, scene, terminal,
telemetry store, passive controller, experiment controller, and diagnostic panels.
The demo Vite build replaces only the `runtime-api` factory. `LinkHubApi` uses
an injected in-memory transport instead of network HTTP. The normal build retains
the real HTTP transport and does not import the simulator; neither build
monkey-patches global `fetch`.

```powershell
npm --prefix linkhub-ui run dev:demo
npm --prefix linkhub-ui run build:demo
```

The build writes `dist-demo/`, separately from the live UI's `dist/`. Serve the
output with any static HTTP server; double-clicking the HTML via `file://` is
not supported by browser module security. Relative asset URLs support both
the GitHub project-site subdirectory and other static hosts. Once loaded, the
demo needs no network connection; it does not install a service worker for
offline reloads.

#### Interactive experiment (default)

The default demo is a synthetic bench experiment, not automatic flight playback:

On each page load a non-modal tutorial highlights the next real control with a
red box. Follow the instructions, then click **Next**; **Skip tutorial** dismisses
the guide without running commands or changing experiment/motor state.
The final **Finish** returns keyboard focus to the command input. The walkthrough
is demo-only, is absent from recorded replay, and can be restarted by refreshing
(which also resets the synthetic experiment).
It first explains RAWES's wind-driven rotor kite and ground-generator pumping
cycle, the purpose of the bench interface, and how the synthetic bench differs
from flight. It identifies the real kit's ArduPilot traditional-helicopter
configuration, distinct from the demo's simplified controller.
A UI/panel overview follows, then the **Cameras** dialog and a sample
QR before experiment creation.
The QR encodes a demo message, not a pairing URL: it does not connect a phone,
request camera access, or record video. The guide explains the real same-network
phone setup separately.

1. Click **Start Experiment**, enter a name, and start. Allow the simulated
   snapshot check to complete (about one second; the UI polls every two seconds).
2. Enter `run passive` in the terminal. The normal controller arms, waits for
   simulated heli runup, enters GUIDED_NOGPS, and verifies three seconds of
   quiet attitude before enabling passive controls.
3. The simulated motor connects automatically, stopped. To spin the rotor,
   set its speed and click **Start**. The drive is independent of vehicle arming:
   this is a fake external bench motor, not a rotor flight motor.
4. Return to the terminal input and keep it focused for keyboard controls: arrow keys for
   roll/pitch, `,`/`.` for yaw, `-`/`=` for thrust, and Space to recapture.
   The `=` key (the +/= key without Shift) increases thrust; `-` decreases it.
   Open **Yaw** and **Wobble** for synthetic live diagnostics.
5. Add segment labels with `experiment mark LABEL`. Click **Stop** to ramp the
   motor down, wait for rotor spin-down, apply safe-off, and finish.

All experiment state and the bounded telemetry journal exist only in browser
memory. Nothing is saved or downloaded; refreshing resets everything.
Parameter writes and modes are local to the demo. Disarmed **Swash** setup also
uses the normal controls. Motor commands have the same two-second renewable
lease and five-second full-scale ramp as the real panel. The simulated bench
restrains body roll/pitch: arrow keys change the production roll/pitch targets,
producing sustained cyclic swash and individual blade feathering rather than
tilting the whole vehicle to cancel the error. Yaw remains free to respond.
Rotor inertia, speed-dependent vibration, actuator outputs, and control feedback produce
related telemetry instead of independent random curves. A simplified
arduloop-style cascade runs at 400 Hz: quaternion attitude error produces
shaped, rate/acceleration-limited body-rate targets, followed by per-axis
filtered PID + rate feedforward, integrator limits, and actuator anti-windup.
The cyclic outputs drive the swash telemetry while the rigid bench mount reacts
roll/pitch torque. Only small rotor-driven vibration tilts the body; this is not
a free-flight roll/pitch plant. Live `ATC_ANG_*` and `ATC_RAT_*` gains affect the
actuator response even with the external drive stopped.

Yaw uses an independent finite-torque motor/governor state and rigid 10:1
gearing, following the structure of the
[simulation yaw plant](../design/simulation.md#yaw-motor-plant).
Body yaw rate is motor shaft speed divided by the gear ratio minus rotor
speed. Thus the external drive can spin the hub while disarmed or with
compensation disabled; arming alone does not hold heading. In passive mode,
the yaw rate PID and a simplified servo-output/gyro trim observer command the
compensator. `ENTER_PASSIVE` accepts a fixed nonnegative trim seed or a negative
seed for adaptation, following the
[flight-stack command contract](../design/flight_stack.md#52-yaw-actuator-boundary-and-trim-observer).
ESC RPM follows actual simulated motor speed, including acceleration and
coast-down, rather than instantaneously following throttle. Current is an
illustrative torque-based estimate, not a calibrated electrical model.

Unsupported commands, inputs, and endpoints fail
explicitly rather than pretending to perform calibration or reboot.

The implementation stays inside [src/demo/](src/demo/):
[simulator.ts](src/demo/simulator.ts) owns the fake plant,
[rate-controller.ts](src/demo/rate-controller.ts) owns its simplified rate PID,
[simulated-backend.ts](src/demo/simulated-backend.ts) owns HTTP-shaped state and
experiment/motor endpoints, and [journal.ts](src/demo/journal.ts) shares finite
cursor reads with recorded replay. Only
[demo-runtime-api.ts](src/demo-runtime-api.ts) selects the backend. Production
controllers contain no simulated vehicle behavior or relaxed readiness gates.
The shared experiment result accepts a null artifact path for a backend that
finishes without saving, so the terminal does not claim a file was created or
poll for nonexistent onboard downloads.
The demo finalization dialog reports a simulated journal completion and explicitly
skipped phone, GoPro and onboard-log tasks. Its destination says no experiment
data was saved; acknowledgment clears only browser-memory status.

The checked-in recording supplies initial parameter values, with explicit
safe-off and short simulated runup overrides. Hardware journal samples informed
the message shapes and approximate bench RPM/rate ranges; this is **not**
measured telemetry, a calibrated digital twin, ArduPilot/Lua execution, or
flight-physics validation. Profiles cap local delivery at the model's 100 Hz
telemetry sample rate. The controller omits ArduPilot's full target shaping,
notches, pirouette compensation, spool logic, and EKF; roll/pitch omit detailed
rotor aerodynamics and tether mechanics. Throughput is an estimate at 64 bytes
per frame, not real link bandwidth. Suspended-tab catch-up and journal memory
are bounded. Cameras,
NTP, physical links, gauge CSVs, onboard logs, and experiment files are not
implemented; clock/snapshot checks are clearly simulated and no phones are
connected.

Integration tests run the production `LinkHubApi`, `TelemetryStore`,
`PassiveController`, and `ExperimentController` through a complete experiment
with global network access forbidden, including readiness gates, control
response, motor shutdown, and storage-free completion.

#### Recorded SITL replay (`?replay`)

Append `?replay` to the demo URL to select the original read-only replay instead.
Its data source is the checked-in
[pumping-cycle.json](src/demo/pumping-cycle.json) fixture, served by
[DemoBackend](src/demo-backend.ts). The local journal uses LinkHub's
message-specific snapshot keys when collapsing state.

The fixture owns source metadata, timing, phases, channel availability, and
parameter values. The UI shows available channels without synthesizing absent
measurements. The header displays phase/playback time, the camera follows the
vehicle, and ground alignment uses the physics/estimator altitude offset.
`SIM_RPM` is explicitly simulation-only rotor RPM, not measured yaw-motor RPM.
`RAWES_TEL_HZ` is a browser-local display setting in the demo.

This is **read-only replay**. The full terminal and panels remain present:
status, parameter reads/listing, config inspection, journal browsing, profile
selection, and Yaw/Wobble analysis use their normal production paths. Commands,
arming/disarming, mode changes, raw sends, calibration, reboot, and vehicle
parameter writes return an explicit read-only error without changing playback.
Nothing can reach hardware.

Profiles thin browser-local delivery only; they never increase the recorded
sample rate. Missing messages stay missing. The throughput popover estimates
traffic at 64 bytes per delivered frame, not measured link bandwidth. Boot and
arrival timestamps are rebased monotonically each loop so the production chart
readers keep working. The natural end-to-start cut is not an invented blending
trajectory. Browser journal history and catch-up after a suspended tab are
bounded. Cursor reads skip already-consumed records, and throughput scans only
the trailing three seconds rather than the full retained journal.

The browser-local adapter replaces the Rust service, not the frontend control,
rendering, or analysis code. This demo does not validate binary MAVLink transport
or the Rust service. Integration tests exercise the production `LinkHubApi`,
`TelemetryStore`, `CommandRunner`, `PassiveController` reconciliation,
`YawRecorder`, and `WobbleRecorder`.
Chart polling releases each completed delay's abort listener, keeping cancellation
cost bounded across replay loops and long-running live sessions.

To generate a replay fixture from selected run artifacts:

```powershell
uv run python -m analysis.export_demo_cycle simulation\logs\<test_name> --journal simulation\logs\<test_name>\linkhub\<run_id> --linkhub linkhub\target\debug\linkhub.exe --cycle <cycle>
```

The exporter uses `linkhub query ... show --json`.
Only the compact `src/demo/pumping-cycle.json` is shipped; raw logs and physics
CSV files are not published. Its metadata records the source run, channel
provenance, selected timestamps, and source telemetry SHA-256. Deployment builds
consume that checked-in recording and do not need a local SITL run or exporter.

To publish, select **Settings > Pages > Build and deployment > GitHub Actions**
on the repository. `.github/workflows/pages.yml` tests and builds the demo, then
deploys it after relevant pushes to `main` or a manual workflow dispatch.
The default project-site URL is `https://mcroomp.github.io/windpower/`.
No live service or credentials are required.

### Live UI

From the repository root, launch a previously built UI plus LinkHub:

```powershell
.\run_linkhub_ui.cmd auto
```

For SITL:

```powershell
.\run_linkhub_ui.cmd tcp:127.0.0.1:5760
```

Add `--build` to rebuild the browser assets and release LinkHub binary before
launching (Bluetooth support is always included). This reuses the installed
repository-local Node.js runtime and UI dependencies without checking for
updates or reinstalling them. Missing build tools or Node.js are installed;
`npm ci` runs only when `linkhub-ui/node_modules` is absent. Rust builds use
the existing lockfile (`--locked`), downloading only missing dependencies.
It skips Python setup, Ruff, Pyright, and the standalone TypeScript check:

```powershell
.\run_linkhub_ui.cmd --build auto
```

Add `--ip` to use the local IP instead of the `.local` computer name in
displayed URLs and the camera QR code:

```powershell
.\run_linkhub_ui.cmd --ip auto
```

See [phone HTTPS identity](../design/linkhub.md#phone-video) for address
selection and certificate behavior.

`setup.cmd` owns tool installation, uv-managed Python, dependencies, and both
builds; see the [root setup instructions](../README.md#running-tests).
Run it directly to refresh runtimes and synchronize dependencies, including
after changing the UI dependency manifests.
The launcher also runs setup automatically when either build artifact is
missing or the existing LinkHub binary rejects the launcher's arguments. It
checks argument compatibility with `serve --help` before opening connections.
With compatible artifacts present, a camera-disabled launch needs no Python or uv.
The optional GoPro worker requires the repository's uv-managed Python environment.

`run_linkhub_ui.cmd` also:

- accepts `--config FILE`, or discovers `linkhub.local.yaml`; explicit positional
  connection, baud and port arguments override its settings. See
  [local YAML configuration](../linkhub/README.md#local-yaml-configuration);
- leaves baud unrestricted by default so LinkHub probes
  `115200,57600,38400,19200,9600` and can move between native USB and a
  telemetry radio; set a numeric baud only when intentionally restricting the
  scan;
- defaults the HTTP port to `8999`;
- listens on `0.0.0.0` (all network interfaces) for HTTP and HTTPS. From another
  device, use `http://<computername>.local:8999` or
  `https://<computername>.local:9443`, not `0.0.0.0`. The HTTPS certificate and
  camera QR code use that `.local` hostname by default; `--ip` uses the selected
  local IP instead when hostname resolution is unavailable.
  Windows Firewall must allow the selected ports on the trusted network.
  See [phone HTTPS identity](../design/linkhub.md#phone-video);
- serves `linkhub-ui\dist` through LinkHub's `--static-dir`;
- enables the optional external motor backend with `--motor-name-prefix BLDC`,
  automatically connecting a single match with the motor off;
- adds `--no-cache` so a browser refresh picks up a new build immediately.

For trusted LAN access, opt in to a persistent Windows Firewall rule:

```powershell
.\run_linkhub_ui.cmd --configure-firewall auto
```

Approve the administrator prompt. Only the firewall helper is elevated; LinkHub
continues under the original user. The rule allows inbound TCP for this
checkout's LinkHub executable, using the selected HTTP and HTTPS ports, from
`LocalSubnet` on **Private** networks only. Repeating the option updates the
same `RAWES-LinkHub-Private-LAN` rule, including changed ports or executable path.
Normal launches never change firewall rules. Cancellation or configuration
failure prevents startup. Public networks, explicit block rules, and managed
firewall policy are not overridden; rule creation does not prove remote
reachability. Use only a trusted LAN, not Internet port forwarding.

To remove the rule, run `Remove-NetFirewallRule -Name RAWES-LinkHub-Private-LAN`
in an administrator PowerShell.

## Bluetooth motor panel

LinkHub automatically discovers and connects the motor using the **server's
Bluetooth adapter**, not Web Bluetooth on the browser machine. No scan,
selection, or connect controls are needed. Devices must advertise a name starting
with the configured prefix and expose Nordic UART. Only one match is accepted;
ambiguity is reported rather than choosing a device. Discovery uses the configured
scan timeout (10 s by default), with retries after errors or Bluetooth loss.
For a manually launched LinkHub, pass `--motor-name-prefix BLDC` to enable it.
An absent adapter or motor does not prevent the rest of LinkHub from starting.

Connecting leaves the motor off. Set the **Speed** slider and click **Start**.
The slider commands speed percentage, not closed-loop RPM. While running,
changes update the command; zero speed and **Stop** stop it.
The motor is forward-only. Status displays the applied and target percentages.
All changes use the server-owned smooth profile; see the
[profile limits and hardware limitations](../design/linkhub.md#bluetooth-bench-motor).
The panel can remain open alongside the flight diagnostic/calibration panels.

Only an explicit **Start** starts browser lease renewal. Collapsing details
keeps renewal active and leaves the slider and **Stop** visible.
Hiding the tab, leaving the page, Escape, or a failed request stops renewal and attempts safe-stop.
After a browser crash/network loss the server's 2 s command lease expires;
the supervisor starts controlled ramp-down on its next profile tick. Stops are
not immediate; the request waits for the server-owned ramp to finish. There is no
automatic restart after expiry or reconnect.
Another client's running motor is displayed but never adopted for renewal.
Bluetooth loss revokes renewal and disables speed/start/stop controls. The panel
shows the motor state as unconfirmed, not off, while LinkHub retries automatically.
After reconnection, click **Start** to restart; reconnecting alone never resumes
the motor. Control-session IDs prevent delayed pre-stop or pre-reconnect lease
requests from restarting it.
The interactive demo simulates this backend without accessing Bluetooth;
recorded replay leaves it unavailable.
Keep clear of the mechanism; a transport-level stop is not physical stop feedback.
See [LinkHub motor semantics](../design/linkhub.md#bluetooth-bench-motor).

## Experiments

Arming and the bench motor are locked until an experiment is running. Click
**▶ Start Experiment** in the terminal header and enter a name and what is
being tested. Starting creates the experiment's directory and saves those
details in `experiment.txt` there. While locked, the terminal refuses `arm`, `run passive`, and raw
`ARM_DISARM` arm requests, and the motor panel's **Start** is disabled.
`stop`, `disarm`, `run collective`, and calibration commands stay available.

Start closes the dialog and shows **Stop** with the elapsed time as soon as
LinkHub creates the experiment. The terminal reports the parameter/script
snapshot and video checks separately as they update in the background. Arm and
motor controls still require a complete snapshot and, for every connected phone,
at least two uploaded chunks and a non-empty experiment video file. Video checks
that remain pending after 15 s are flagged as failed. A phone heartbeat
claiming to record is not enough: LinkHub must have saved the video data.
Experiments without connected phones remain allowed and are reported as such.
The snapshot status follows LinkHub's [capture result](../design/linkhub.md#experiments)
and reports the saved parameter count and script names, or the failure reason.
Failed checks do not end the experiment; Stop still performs the normal
shutdown and saves the journal. In the terminal or CLI, `experiment status`
reports the snapshot and `video_check` together.
The controller rechecks cameras on status refresh and before arm/motor actions.
An enabled GoPro is a required camera: only LinkHub's verified `recording`
state permits readiness. Starting, idle, disabled-after-enablement, or failed
states keep new arm/motor actions locked, even with no phones connected.
The UI shows the configured model and errors without assuming HERO3-specific
protocol details; camera adapters, network access and credentials stay on the
LinkHub host (see [GoPro ownership](../design/linkhub.md)).
Missing phones, finished recordings, or video with no new chunk for 10 s
block new arm and motor starts until verification recovers. They do not
interrupt lease renewals for a motor already running in the same experiment.
Phones seen
during an experiment remain required for that controller's lifetime, even if
they disconnect. Reloading discovers the phones currently registered on the
server. This check proves incoming data was saved, not that the image is
correctly aimed or that the whole file is playable.

While an experiment runs, the button shows **■ Stop** and the elapsed time.
Use `experiment mark LABEL` (for example `experiment mark collective high`)
at each change of test condition; each mark starts a named segment that the
analysis tools summarise separately.
Stop runs these steps in order:

1. latches server-side shutdown to block motor starts and renewals, then ramps
   the Bluetooth motor down and waits for the ramp to finish;
2. waits up to 60 s for rotor RPM to fall to about zero (if RPM telemetry is
   missing, it warns and continues);
3. applies canonical safe-off, which disarms the vehicle;
4. saves the experiment's journal window as `mavlog.json` in the experiment
   directory. With `run_linkhub_ui.cmd`, experiment directories land in
   `simulation/logs/linkhub/experiments/`. LinkHub then downloads the
   experiment's new onboard logs into the same directory as
   `onboard-<id>.BIN` (see [Experiments](../design/linkhub.md#experiments)).
   The same browser terminal shows the log check, download start, periodic
   per-file progress, and the result (including no new logs or an error).

An experiment started with no motor or vehicle connected can stop and save
without sending hardware commands. Initial MAVLink status has no mode flags
until a heartbeat arrives; absence of telemetry is not a disarm confirmation
for a previously connected vehicle.

Stop immediately opens a finalization dialog. It first shows the existing
motor ramp-down, rotor spin-down and safe-off stages, then the server's artifact
tasks: journal, expected phone streams, GoPro and onboard logs. Known byte totals
use determinate progress; unknown totals remain explicitly indeterminate.
Phones remain pending until their final chunks are finalized, and log downloads
can continue after the active experiment is cleared.

The dialog stays open through completion and retains the filesystem destination,
an **Open saved data directory** link to LinkHub's browsable experiment files, and any
artifact errors until **Acknowledge / close** succeeds. **Retry failed artifacts**
uses only the server artifact retry endpoint; it never repeats physical Stop,
starts a recording or rewrites a completed journal. A failed safety shutdown
instead offers **Retry safety shutdown**, preserving the original stop sequence.
One **Cancel remaining tasks** button appears while finalization is incomplete.
It requests cancellation of the whole job, including during protected phases;
the server defers cancellation until those phases finish safely.
It cancels remaining uploads/downloads together, never individual
rows or motor shutdown, safe-off, journal saving or GoPro shutter stop. Protected
phases must finish. Already saved files remain, and status polling continues until
all tasks settle. Cancelled tasks retain their received-byte counts and can be
retried if the server marks them retryable. The server persists `cancel_requested`;
the disabled **Cancellation requested** state survives browser reload.
Save-response/status failures remain explicit and block dismissal; **Retry
status** reconnects without assuming completion. Reload resumes the latest
unacknowledged finalization from LinkHub. New local starts wait for acknowledgment;
the server separately gates shared camera/phone resources until released.

If a safety step fails, for example the rotor is still turning or the motor stop
times out, the experiment stays open with motor starts locked so you can press
**Retry stop**. Reloading preserves the server's shutdown latch. See the
[server interlock and physical-stop limitations](../design/linkhub.md#bluetooth-bench-motor).
The terminal (and Node CLI) offers `experiment status`,
`experiment start NAME [--description TEXT]`, and `experiment stop`.
See [LinkHub experiment semantics](../design/linkhub.md#experiments) for the
file format.

To record video, click **📷 Cameras** (it shows how many phones are connected)
and scan the QR code with each phone. Accept the self-signed certificate
warning and tap **Enable camera** once, then leave the page open. Choose the
resolution and frame rate on the phone; use **Apply camera settings** to change
them between recordings. See [phone video](../design/linkhub.md#phone-video)
for capture settings and device support. The camera list shows each phone's
actual resolution and frame rate; click a camera to open a periodically
refreshed image preview, even outside an experiment. From then
on, every phone records each experiment automatically into its own video file
in the experiment directory, starting on **Start** and finishing on **Stop**.
Tap **Disconnect** on the phone to finish any recording and remove it.
The camera header shows how many connected phones have verified recordings;
it only lights up when all connected phones are verified.
Phones need the same network. They also need LinkHub on the LAN with HTTPS
enabled; `run_linkhub_ui.cmd` does this on port 9443. See
[phone video](../design/linkhub.md#phone-video).

## `npm` scripts

`linkhub-ui\package.json` defines the following scripts:

| Command | What it runs | Notes |
| --- | --- | --- |
| `npm run build` | `tsc --noEmit && vite build` | Type-checks, then writes static assets to `dist\`. |
| `npm run build:demo` | TypeScript check + standalone Vite build | Writes the offline demo to `dist-demo\`. |
| `npm run dev:demo` | Demo Vite dev server | Runs the interactive browser simulator; append `?replay` for recorded SITL playback. |
| `npm run cli -- <command>` | esbuild runner + Node | Bundles the CLI quickly under `tmp\linkhub-cli\`, then runs it against LinkHub; defaults to `http://127.0.0.1:8999`. |
| `npm run cli:debug -- <command>` | Node inspector + esbuild runner | Runs the same CLI paused on startup for a VS Code/Chrome debugger. |
| `npm run dev` | `vite --host 127.0.0.1` | Frontend-only Vite dev server bound to loopback. The command does not set a port, so Vite chooses its default port. |
| `npm run test` | `vitest run` | One-shot test run. |

There is no checked-in Vite proxy configuration and the frontend uses relative
`/v1/...` fetches, so `npm run dev` is only a frontend server. If you need the
live LinkHub API, either serve the built UI through LinkHub or put your own
reverse proxy in front of the dev server.

Telemetry waits used by the shared browser/CLI passive controller reject with
the signal's abort reason on cancellation, including when the signal was
already aborted before the wait began, rather than reporting a later timeout.

## Node CLI

The npm CLI and browser terminal share `CommandRunner`, `PassiveController`,
`TelemetryStore`, `LinkHubApi`, parameter parsing/merging, and generated
protocol code. The CLI is only a process/input-output and file-loading adapter;
it does not maintain a second passive-start implementation. The CLI uses a
small esbuild runner and Node filesystem reads for fast iteration, while the
browser keeps its Vite raw-file imports and full Three.js build. Every CLI
invocation checks the CLI TypeScript dependency tree and rebuilds its
source-mapped bundle only when those sources changed; it never rebuilds the
browser or Three.js bundle. Pass `--rebuild` before the command to force it:

```powershell
.\rawes --rebuild help
```

From the repository root:

```powershell
.\rawes status
.\rawes hub status
.\rawes journal cursor
.\rawes journal read v1:0 --messages HEARTBEAT,STATUSTEXT --direction rx
.\rawes param get RAWES_MODE
.\rawes param set RAWES_MODE 0
.\rawes rates set ATTITUDE=0 RPM=5 BATTERY_STATUS=default
.\rawes config check
.\rawes run passive --duration 30 --trim thr=0.342
.\rawes run collective --duration 30 --trim thr=0.5
.\rawes stop
```

The npm form remains available for automation:

```powershell
npm --prefix linkhub-ui run cli -- status
```

Use a non-default LinkHub endpoint with either form:

```powershell
.\rawes --server http://127.0.0.1:8999 status
```

`run passive` and `run collective` keep the Node process alive until the duration expires or it
receives Ctrl+C. Both paths call the shared canonical safe-off implementation.
Passive entry/capture uses acknowledged Lua commands; ongoing thrust/offset
and setup inputs remain named values. The
[flight-stack wire contract](../design/flight_stack.md#command-setpoint-and-telemetry-roles)
owns the exact split.
The standalone `stop` command and its `disarm` alias apply that same safe-off
sequence, so either can recover a run started by another CLI or browser
process. This also requests the Bluetooth rotor motor's controlled stop,
concurrently with vehicle cleanup; motor-stop errors are reported without
preventing disarming. See the [safe-off owner](../design/arming.md#ground-side-arm-and-disarm).
`arm [--force]` sends and confirms a direct arm request; `--force`
explicitly bypasses ArduPilot pre-arm checks and is only appropriate for
secured bench hardware.

The shared `LinkHubApi` also supports service and vehicle status, current
journal cursor and flush, finite filtered message reads with generation-change
protection, decoded message send, arbitrary `COMMAND_LONG`, typed single and
batch parameter operations, confirmed mode/arm state transitions, and message
rates/intervals. These methods are used by both the browser and Node runtimes.
`getParameters(names, timeoutMs, retries)` reads a selected group through one
pipelined batch operation, returning a map of typed parameter records.
The yaw chart uses it for the output-9 range and yaw slope, avoiding competing
single reads with overlapping timeout budgets. API behavior is owned by
[LinkHub parameter semantics](../design/linkhub.md#parameter-values).
Core CLI commands print API records as JSON so they can be used in scripts:

```text
hub status
journal cursor
journal flush
journal read AFTER [--messages A,B] [--direction rx|tx] [--wait S]
                   [--limit N] [--collapse]
                   [--expected-generation TOKEN]
message send NAME COMPACT_JSON_FIELDS
command send MAV_CMD_NAME [PARAM ...] [--timeout S]
param get NAME
param list
param set NAME VALUE [--type MAV_PARAM_TYPE_NAME]
mode set CUSTOM_MODE
arm [--force]
disarm
rates set MESSAGE=HZ|default [MESSAGE=HZ|default ...]
```

`message send` accepts one compact JSON object argument, for example:

```powershell
.\rawes message send NAMED_VALUE_FLOAT '{"time_boot_ms":0,"name":"TEST","value":1}'
```

For an inspector session:

```powershell
npm --prefix linkhub-ui run cli:debug -- --server http://127.0.0.1:8999 status
```

## Browser interface

Supported terminal commands are dispatched by the shared `src\commands.ts`;
`src\terminal.ts` owns browser input/output:

```text
status
hub status
journal cursor|flush
journal read AFTER [--messages A,B] [--direction rx|tx] [--wait S]
message send NAME COMPACT_JSON_FIELDS
command send MAV_CMD_NAME [PARAM ...] [--timeout S]
param get NAME
param list
param set NAME VALUE [--type MAV_PARAM_TYPE_NAME]
mode set CUSTOM_MODE
arm [--force]
disarm
rates set MESSAGE=HZ|default [...]
config check [--all]
config apply [--all]
run passive [--force] [--duration S] [--trim thr=0.342]
            [--roll DEG] [--pitch DEG] [--yaw DEG]
run collective [--duration S] [--trim thr=0.5]
compass calibrate [--mask N] [--retry] [--autosave] [--delay S]
compass accept
compass cancel
reboot
stop
help
```

`reboot` sends `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` (param1 = 1, a normal
autopilot reboot). It refuses while the vehicle is armed (ArduPilot refuses too),
during a passive run, and during a compass calibration. The link reconnects by
itself. The vehicle comes back in its `INITIAL_MODE`, which the hardware defaults
set to ACRO (`config apply` writes it); run `stop` afterwards to verify the
canonical safe-off state.

`compass calibrate` sends `MAV_CMD_DO_START_MAG_CAL` and streams
`MAG_CAL_PROGRESS` and `MAG_CAL_REPORT` until every compass reports a final
result (Esc, Ctrl-C in the CLI, or `compass cancel` aborts):

- it refuses while armed or during a passive run, and the vehicle only
  calibrates compasses that are healthy with `COMPASS_USE`/`USE2`/`USE3`
  enabled, so a bare `FAILED` usually means one of those;
- `--mask` selects compasses (bitmask 0..7, default 0 = all), `--retry` lets the
  vehicle restart a failed fit, `--delay` waits S seconds before starting, and
  `--autosave` saves on success;
- without `--autosave` a successful result is held on the vehicle until
  `compass accept`; offsets apply after a reboot, which the UI never triggers;
- ArduPilot only streams these two messages when asked (they belong to its
  EXTRA3 stream), so the command requests them at 2 Hz and returns them to the
  vehicle's default rate when it ends. Reports repeat while a result is held,
  so the UI prints each distinct result once and ignores anything the vehicle
  sent before it accepted the start command.

### Swash calibration panel

Expand **Swash** for collective/cyclic calibration. Its summary always shows
live S1/S2/S3 PWM telemetry. Startup reads limits and telemetry but does not enable
movement. Confirm secured hardware, then **Enable movement**.

- Drag the cyclic pad or choose a cardinal-limit or center button.
- Use the collective slider from 0 to 100% of configured collective travel.
- Edit `H_COL_MIN`, `H_COL_MAX` (microseconds), and `H_CYC_MAX` (centidegrees)
  while stopped, then explicitly **Apply limits**. This also sets
  `SERVO1_TRIM`, `SERVO2_TRIM`, and `SERVO3_TRIM` to the collective midpoint,
  rounded down (1200..1557 gives 1378 us). It can move the swash even while
  disarmed; confirm secured hardware and clearance first. All six values use
  one batch write, with disarmed checks before submission and after verification.
  The batch is not atomic and does not guarantee endpoint-write order.
  Its response and independent readbacks are checked, including equal midpoint trims and valid mixer
  calibration. Partial writes or inconsistent readbacks are errors, not
  success; reload and verify before continuing. **Reload limits** refreshes
  the limits and mixer calibration, including trims. Settings are not
  automatically restored on Stop.
- The neutral readout shows the draft midpoint and all three loaded trims,
  explicitly indicating whether they match. Matching numeric settings do not
  establish zero blade pitch or mechanical clearance.
- The read-only calculated S1/S2/S3 min/max updates as the draft limits change,
  without writing parameters. It predicts the full configured cyclic envelope,
  not just the current slider position; see the
  [mixer assumptions and clipping](../design/hardware.md#swashplate-and-servos).
- For an automatic single-circle sweep, center cyclic, open **Automatic cyclic
  sweep...**, choose radius/duration in its modal dialog, confirm clearance at
  the current collective, then **Sweep one circle**. The dialog shows a live
  commanded-position graphic, roll/pitch/collective values, and servo PWM.
  **Stop / close** or Escape
  closes the modal and applies safe-off. **Stop / safe-off** exits setup;
  collapsing details does not stop movement. The summary keeps **Stop / safe-off**
  available; page disposal also stops movement started by the panel.

This uses the existing collective mode 6, extended to accept fresh cyclic
commands. Deploy the updated Lua before use; a browser rebuild alone does not
update the vehicle. Stale servo telemetry inhibits/aborts panel movement.
The [arming owner](../design/arming.md#disarmed-collective-setup) defines the
watchdog, limit-write, and physical-clearance safety contract.

`run collective` is disarmed-only, collective-only command-line setup (default 50%).
The browser displays **servos live**; minus/equals adjusts collective by 5
percentage points, and Escape or `stop` returns to neutral safe-off. The CLI
uses `--trim thr=...` to select the value and Ctrl-C or `--duration` to stop.
It does not arm, and passive attitude controls are inactive. Secure the
mechanism before use. The vehicle watchdog and full safety contract are owned
by [Disarmed collective setup](../design/arming.md#disarmed-collective-setup).
The updated Lua script must be deployed before using this command; rebuilding
the browser alone does not update the vehicle.

During a passive run, the browser hotkeys are:

```text
Arrows = roll/pitch
Minus or equals = thrust
Comma or period = yaw
Space = recapture the current direction and clear roll/pitch/yaw offsets
Esc = stop
```

`config check` compares the live vehicle against:

- `tests\sitl\rawes_common_defaults.parm`;
- `hardware\rawes_hardware_defaults.parm`;
- and, with `--all`, `tests\sitl\copter-heli.parm`.

Calibration-only sensor values are excluded. `config apply` writes only
differing parameters in one batch, verifies them, and refuses while armed or
while a passive run is active.

### Yaw-trim bench sweep

The standalone `scripts\yaw-trim-sweep.ts` records a bounded trim ladder through
the shared LinkHub HTTP client. Follow the hardware prerequisites and safe-off
procedure in [the arming owner](../design/arming.md) before operating it.
From `linkhub-ui`, inspect its options without connecting to hardware:

```powershell
npm exec -- vite-node --script scripts\yaw-trim-sweep.ts --help
```

`--check` only checks the existing connection and required telemetry; it never
arms. An actual sweep requires an explicit operator invocation. On exit the
script calls the production passive controller's canonical cleanup, restores
the saved yaw gains, and requires fresh output-9 telemetry to verify safe-off.
Missing telemetry or cleanup failures produce a nonzero exit status. Recordings
and summaries go under `simulation\logs\calibrate\yaw_trim_sweep_<timestamp>`.

## Wire contract

LinkHub serializes MAVLink enumerations as `{"type": "MAV_X_NAME"}` objects and
bitmasks as ` | `-joined name strings (`""` when empty); `custom_mode`, ids and
counts stay integers. `src\generated\protocol.ts` (generated by `linkhub-clientgen`,
never hand-edited) holds the typed enums and field interfaces; `src\mav.ts` holds
the hand-written `enumName`/`enumIs`/`parseFlags`/`isArmed` helpers. Names outside
the generated enums are tolerated, and commands and parameter types are sent as
`{type: ...}` objects.

## Telemetry behavior

The selector beside the connection state is populated from
`src\telemetry-profiles.json` and applies the selected display telemetry profile
through `PUT /v1/mavlink/message-rates`. A profile may declare a
`connection_prefix`; a connection starting with it (for example `ble:`) uses
that profile. Otherwise each profile declares its minimum serial baud
(`minbaud`, `null` for connection-selected profiles). On each connection
generation, the UI selects the highest-rate
profile whose minimum fits the detected baud; below every minimum it uses the
lowest-rate profile. Connections without a baud, such as Wi-Fi/TCP, use the
highest-rate profile. A manual selection remains active until the connection
generation changes.

| Message | Wi-Fi | BLE | Radio |
| --- | ---: | ---: | ---: |
| `ATTITUDE` | off | off | off |
| `ATTITUDE_QUATERNION` | 300 Hz | 50 Hz | 10 Hz |
| `ATTITUDE_TARGET` | 300 Hz | 50 Hz | 10 Hz |
| `SERVO_OUTPUT_RAW` | 300 Hz | 50 Hz | 10 Hz |
| `PID_TUNING` (yaw) | 200 Hz | 50 Hz | 4 Hz |
| `LOCAL_POSITION_NED` | 10 Hz | 10 Hz | 5 Hz |
| `BATTERY_STATUS` | 2 Hz | 2 Hz | 1 Hz |
| `RC_CHANNELS` | 1 Hz | 1 Hz | 1 Hz |
| `RPM` | 100 Hz | 20 Hz | 5 Hz |
| `EKF_STATUS_REPORT` | 2 Hz | 2 Hz | 2 Hz |
| `VIBRATION` | 2 Hz | 2 Hz | 2 Hz |
| `ESC_TELEMETRY_1_TO_4` (see note) | 10 Hz | 5 Hz | 1 Hz |
| `RAWES_TEL_HZ` (parameter, `DEBUG_FLOAT_ARRAY` rate) | 20 Hz | 10 Hz | 2 Hz |

The BLE profile requests lower rates than Wi-Fi to leave transport capacity
for command acknowledgements and parameter replies.

Each profile in `src\telemetry-profiles.json` has `label`, `minbaud`, `rates`
(message rates in Hz, `0` = off) and `params` (vehicle parameters written as
floats after the rates). Rates and parameters persist on the vehicle, so every
profile must set exactly the same keys; the loader throws otherwise, which
guarantees that switching profiles never leaves a stale value behind. A rate
the vehicle rejects fails the profile (later entries in the file are not
applied, so keep optional messages last); a parameter that cannot be written,
for example `RAWES_TEL_HZ` while `rawes.lua` is not loaded, is reported as a
warning and the rates stay in effect. Parameters owned by a profile are
excluded from `config check`/`config apply`, otherwise `config apply` would
reset them to the `.parm` default.

`ESC_TELEMETRY_1_TO_4` is the only ESC block ArduPilot accepts an interval for
(`5_TO_8` and `9_TO_12` return `MAV_RESULT_DENIED`, which would fail the whole
profile). The request makes the autopilot emit whichever blocks have data, so
the yaw motor on output 9 arrives as `ESC_TELEMETRY_9_TO_12`. While disarmed
ArduPilot holds the DShot output off, so no ESC frames arrive until the motor
is armed.

`ATTITUDE` is requested at rate 0, which disables it on the vehicle: it is
redundant with `ATTITUDE_QUATERNION`, which carries the same body rates, and
the overlay's roll/pitch/yaw are computed from the quaternion
(`src\attitude.ts`, ZYX convention). Other tools that need `ATTITUDE` (for
example `calibrate`) request their own stream when they run.

Changing the selector applies the new profile immediately. A manual choice is
kept until the connection generation changes, then the connection/baud-based selection
runs again.

The Wi-Fi profile has `minbaud=1500000`; slower serial links get the Radio
profile. A flight controller's native USB (LinkHub status `native_usb`,
identified by its board USB vendor ID) reports a nominal 115200 baud but is
not radio-limited, so it gets the highest-rate profile like a network link.
USB-serial adapters (FTDI, Silicon Labs and similar, as used by SiK radios)
and unrecognized boards keep the baud-based choice; select Wi-Fi manually for
an unrecognized board's USB.
High-rate display streams share capacity with file/log transfers.
`PID_TUNING` is sent by
the autopilot only for axes in `GCS_PID_MASK` (hardware defaults set it to 4,
yaw). Rates persist on the vehicle, so every profile sets `PID_TUNING`
explicitly.

The UI also consumes other messages when present:

- `HEARTBEAT` for mode/armed state;
- the RAWES diagnostic `DEBUG_FLOAT_ARRAY` (`array_id` 1) for the overlay's
  `YFF_U` yaw-motor command and `YFF_T` yaw trim (`H_YAW_TRIM`, the Lua
  observer output), both shown as inactive while disarmed; the key order is in
  `src\diag-array.ts` and owned by
  [flight stack](../design/flight_stack.md);
- `EKF_STATUS_REPORT` for status text (`status` prints the set flag names);
- `RPM.rpm1` for measured yaw-motor speed. The 3D view divides motor RPM by
  the 10:1 gearbox ratio and spins the rotor at that measured output speed.

Reads use `GET /v1/mavlink/messages` with `collapse=true` and
`max_lag_ms=1000`, so the browser does not replay stale backlog beyond one
second. A generation change clears reconstructed state and causes the display
message-rate configuration to be requested again.

The instrument-bay antenna and black arrow extend outward from the hub,
perpendicular to the axle on the FRD -X side, and follow the device's measured attitude.

The airframe model uses +X forward, +Y up toward the rotor, and +Z right.
Its model-to-FRD mapping is `(x, z, -y)`: model +Y is body -Z, while the
short tether stub extends along body +Z. A level attitude therefore puts the
rotor above the instrument bay and the tether below it. Apply the measured
body-to-NED attitude before mapping NED into the scene as `(east, -down, -north)`.
The stub is an airframe detail, not a reconstruction of the full tether to
the ground anchor.

The yellow reference arrow is driven by `ATTITUDE_TARGET`. Its quaternion `q`
is interpreted as `[w, x, y, z]`, and the arrow points along the target
upper-axis direction (opposite FRD body-down), not the current rotor axle. It
is hidden until a target arrives and cleared on disconnect or generation
change.

The target-error bullseye next to the swash instruments compares the measured
and target upper rotor-axis directions. Center means the directions coincide;
the dot shows forward/right error in the current hub frame and the number is
the total axis-angle error. It intentionally ignores yaw about the rotor axis.

Position, attitude, target, and RPM are display-only smoothed. The smoothing
time constant is 80 ms. The rotor holds the last valid RPM through telemetry
gaps; disconnects and generation changes clear reconstructed state.

### Blade collective and cyclic

The shared live/demo rotor feathers each blade about its own span, rather than
tilting the whole disk to represent cyclic. The pose comes from received
`SERVO_OUTPUT_RAW` outputs 1–3 on port 0, not attitude targets or keyboard
commands, and remains visible during disarmed swash setup.

The H3-120 inverse in [swashplate.ts](src/swashplate.ts) first undoes each
servo's trim, reversal and optional `H_SW_LIN_SVO` correction, then recovers
roll/pitch cyclic and collective with `H_SW_COL_DIR` and `H_COL_MIN/MAX`.
Collective is mapped to `H_COL_ANG_MIN/MAX`; cyclic uses the estimated 0.3 rad
per normalized unit from the rotor definition. Each blade receives collective
plus the azimuth-dependent cyclic harmonic used by
[the simulation swash model](../simulation/swashplate.py).
The mesh, outline, blade-identification dots and tip crosses feather together;
housings and hub structure remain rigid.

One blade's chordwise tip-cross ends leave thin fading ribbons: red for the
leading-edge side and blue for the trailing-edge side. Collective separates
the rings vertically; cyclic adds a once-per-turn height variation. A faint
grey ring marks the neutral plane. Samples retain their historical pitch in
the non-spinning hub frame, so vehicle motion does not draw unrelated tracks.
History is sampled every two degrees, limited to one revolution and four
seconds, and fades with age. It fades away when stopped and clears on missing
pitch data, disconnect/reconnect, generation changes or tab hiding. These
trails use the same inferred blade-pitch scale, with no angular exaggeration.

Calibration is read from the vehicle on connection/reconnection and generation
changes, with subsequent `PARAM_VALUE` updates applied live. The synthetic demo
uses the same path against its editable local parameter map; the experiment
snapshot is separate. Servo-pose changes use the same 80 ms display smoothing.
Missing or unsupported calibration is reported in the terminal without guessed
defaults. Until calibration and valid outputs arrive, or after one second
without valid servo telemetry, the blades are drawn unfeathered. Disconnects
and generation changes clear the reconstruction.

This is an inferred visualization of reported actuator outputs, not measured
blade travel, flap deflection, aerodynamic flapping or mechanical clearance.
The estimated cyclic scale is not a calibrated model of the Kaman linkage.

## Yaw panel

The **Yaw** summary shows live yaw rate, heading-error RMS, and RPM. Expand it
for anti-rotation diagnostics. It needs the Wi-Fi telemetry
profile for full detail; over a slow link it still draws whatever arrives.

Four charts share one time axis (10, 30 or 60 s). Dashed lines are setpoints,
solid lines are measurements, and red shading is the error between them:

| Chart | Setpoint | Measured | Source |
| --- | --- | --- | --- |
| Heading (deg) | heading the target implies | actual heading | `ATTITUDE_TARGET`, `ATTITUDE_QUATERNION` |
| Yaw rate (rad/s) | `PID_TUNING.desired`, attitude-target rate, Lua `OL_YSP` | `PID_TUNING.achieved` | `PID_TUNING` (yaw axis), `ATTITUDE_TARGET`, `DEBUG_FLOAT_ARRAY` |
| Motor command (0-1) | stacked trim + FF + P + I + D | applied throttle (`servo9_raw`), observer target | `PID_TUNING`, `SERVO_OUTPUT_RAW`, `DEBUG_FLOAT_ARRAY` |
| Motor speed (RPM) | | measured RPM, applied throttle on its own 0-1 scale | `RPM`, `SERVO_OUTPUT_RAW` |

Details that matter when reading it:

- **Heading error is a quaternion twist about the rotor axis**, not a
  difference of Euler yaw angles, so it does not wrap at 180 degrees and stays
  defined with the rotor axis horizontal. The dashed heading line is the actual
  heading minus that error.
- **The motor command stack is exact for this vehicle.** ArduPilot sums
  `P+I+D+FF` and adds `H_YAW_TRIM` (the heli yaw output plus the DDFP trim), then clamps to 0-1. With
  `H_DDFP_SPIN_MIN=0`, `SPIN_MAX=1`, `THST_EXPO=0` and `H_COL2YAW=0` the applied
  throttle equals that clamped sum. Changing those parameters breaks the
  equality; the applied line still shows the truth. The trim comes from the Lua
  `YFF_T` (`H_YAW_TRIM`), which is only reported while armed, so it reads zero
  while disarmed. The dotted red lines mark the 0 and 1 limits and red ticks
  mark armed samples at a limit.
- **The observer line** is `YFF_U - YFF_GZ / YFF_A`, the throttle the Lua trim
  observer is converging to, using `RAWES_YAW_SLP` (read at startup and reconnect;
  `0` selects the script fallback slope 0.504 RPM/us).
- **Time alignment.** `ATTITUDE_*`, `SERVO_OUTPUT_RAW` and the Lua array carry
  the vehicle clock and are mapped to the PC clock by the smallest observed
  transit delay. `PID_TUNING`, `RPM` and ESC frames have no timestamp, so their
  arrival times are de-batched to handle bursty delivery by fitting the tightest
  line under the arrivals in blocks
  of about two seconds; a pause over one second starts a new segment. Their
  alignment with attitude is therefore approximate, to about 50 ms.
- **Gaps are real.** Lines break where frames were not received, and a link
  reconnect clears the chart.
- The readout strip shows rate-error RMS, heading-error RMS, the I term's share
  of the output, the share of armed samples at a limit, and the command-to-RPM
  delay (cross-correlation over the last 10 s, only shown above 0.5
  correlation). All use the last 10 s and only armed samples where noted.
- Hover reads every chart at the cursor. **Pause** freezes the view and lets
  you drag to scroll back up to a minute. Markers on the bottom axis show arm
  and disarm, mode changes and important status text.

The panel has its own journal reader (`src\yaw-recorder.ts`) because the
shared telemetry store reads collapsed frames, which would drop almost every
sample of a 300 Hz stream. It starts at the live end of the journal at UI startup
and continues while compact, retaining history when details expand. The data model and maths
(`src\yaw-model.ts`, `src\yaw-math.ts`) are DOM-free and unit tested; drawing is
in `src\yaw-panel.ts`.

## Wobble panel

The **Wobble** summary shows dominant frequency, amplitude, and coverage.
Expand it for the live Pixhawk body-rate frequency analyzer. Like the yaw panel,
its uncollapsed journal reader runs continuously, independently of expansion.

The panel uses `ATTITUDE_QUATERNION.rollspeed`, `pitchspeed`, and `yawspeed` from
the Wi-Fi profile's 300 Hz stream. For each axis it resamples the latest
8-second window, removes the mean, applies a Hann window, and displays
the FFT spectrum and three strongest component frequencies. The selectable
frequency range changes only the displayed spectrum and peak list. All three
plots use one selectable absolute amplitude ceiling (default 0.25 rad/s), so
levels remain comparable across axes and over time. Peaks above the ceiling are
clamped and marked at the top edge; reported component amplitudes remain
unclamped in rad/s.

Occasional gaps do not restart the analysis window. Intervals longer than four
times the median sample interval have zero weight in the FFT rather than being
interpolated across. Amplitudes are normalized by the Hann weights of the
available grid samples, and all axes use the same time grid and missing-data
mask. The grid size follows the nominal sample interval, not the received sample
count, so a gap does not halve the frequency range. The status reports the window
duration, the percentage of usable grid samples, and the FFT grid rate. Missing
data can still introduce spectral leakage; coverage is not a guarantee of
spectral accuracy.

If fewer than 32 usable samples remain, all plots and peak lists retain the last
valid analysis and the status says "Rebuilding after telemetry gap - showing last
valid spectrum". They resume live analysis once enough samples are available.
If attitude telemetry stops for more than two seconds, the status instead says
"No recent attitude telemetry" and identifies any displayed spectrum as held.
A vehicle/journal generation reset clears the held analysis; collapsing details
does not.

The fourth **Dominant mode** plot combines the complex FFT values from all three
body-rate axes at the strongest shared frequency. It draws the principal body
axis and reports roll/pitch/yaw axis shares. Its linearity score is derived from
the two axes of the polarization ellipse: a high score indicates oscillation
about one stable axis, while a low score is labeled circular/multi-axis rather
than presenting an unreliable single axis.

## Throughput and rate-policy status

Implemented today:

- explicit message-rate requests from the browser;
- display of LinkHub-reported `rx_bps` / `tx_bps`;
- a per-message-type RX/TX kbps table, shown by clicking the RX/TX readout
  beside the connection state (click again, click elsewhere, or press Esc to
  close it), built from LinkHub's `rx_bps_by_message` / `tx_bps_by_message`
  and sorted busiest first;
- LinkHub-side 1-second sampling and 3-second averaging;
- `null` throughput while disconnected.

Proposed, not implemented:

- priority tiers;
- rate leases;
- adaptive shedding.

The browser formats the throughput values reported by LinkHub; it does not
estimate rates from filtered telemetry or HTTP payload size.
Next to RX/TX it displays the last reported battery voltage from
`BATTERY_STATUS` (or `SYS_STATUS` if available), and `—` when unavailable or
disconnected.

## Safety and boundaries

Bench commands may change vehicle mode and Lua state. Follow the primary
[arming](../design/arming.md) and [calibration](../design/calibration.md)
procedures; this README is not a hardware operating procedure.

For the system boundary, see:

- [flight stack ownership](../design/flight_stack.md);
- [LinkHub transport and journal semantics](../design/linkhub.md).
