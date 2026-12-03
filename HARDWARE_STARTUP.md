# Hardware Startup History

This is the historical-only record of hardware investigations, measurements,
failures, fixes, and mistakes to avoid repeating. Preserve dated entries and
the commands/symbols they describe, even when the implementation changes.
Consult this file when a problem recurs; it is not a current operating recipe.

Current authority remains with:

- [arming.md](design/arming.md) for safety and startup procedures;
- [calibration.md](design/calibration.md) for operator commands;
- [rawes.lua](scripts/rawes.lua) for active flight-script commands and inputs;
- [linkhub.md](design/linkhub.md) for transport and journal behavior.

Connection details, vehicle state, parameter values, and outcomes below apply
to their recorded sessions only. Re-establish live identity/state before a
hardware operation. Raw run artifacts remain under `simulation/logs/`.

## Lessons learned (do not repeat)

Summarised from the investigations below:

- Do not run an armed passive startup on unsecured stationary hardware.
- Do not assume disarmed means centered swash or motor-off; verify the full
  safe-off invariant.
- Do not treat only PWM 0 as motor-off: `SERVO9_MIN` (e.g. 1000) is also off.
- Do not reconnect the yaw motor while armed or with accumulated trim.
- Do not change compass/EKF yaw-source parameters during a live armed test.
- Do not use MCP access and shell calibration commands on the same serial link
  concurrently.
- Do not assume `SCR_ENABLE` toggling alone proves a new Lua upload is running;
  reboot and verify live script status before arming.
- Do not assume `--duration` bounds an armed run: local HTTP timeouts have
  delayed cleanup well beyond it.
- Flush a running LinkHub journal before querying it offline; short
  auto-started sessions can leave an empty journal on disk.

## Historical investigations

### 2026-12-02 experiment parameter snapshot timeout and successful retest

- The `sweep collective` experiment in LinkHub run
  `8eb0cc1d-964e-4720-b82e-008692506811` failed with
  `download @PARAM/param.pck?withdefaults=1: MAVLink operation timed out`.
  The canonical journal showed four identical `ResetSessions` requests and
  no FTP replies after experiment start; file open was never reached.
  Normal telemetry and `AUTOPILOT_VERSION` replies continued.
- After stopping the service, calibration auto-discovery found SiK on COM6
  at 57600 baud. Independent read-only pymavlink probes over DroneBridge TCP
  then received reset, directory-list and packed-file-open replies, including
  with LinkHub's source component and the original reset sequence. The
  unchanged LinkHub binary downloaded the complete packed file successfully.
  Recovery therefore preceded the operator's subsequent SiK disconnection;
  these observations do not establish which interaction caused or cleared
  the original failure.
- With the operator confirming SiK unplugged, two full start-experiment
  snapshots over DroneBridge completed, each capturing 1087 parameters and
  both Lua scripts with CRC verification. The second explicitly applied the
  browser's Wi-Fi message-rate profile and completed its snapshot in about
  4.3 seconds. Original message intervals were restored afterwards.
- No transfer-code change, parameter write, reboot, script upload, arming or
  motor command was made. Temporary LinkHub services were stopped gracefully.
  Retest journals and snapshot artifacts are retained in
  `simulation/logs/parameter_snapshot_probe_20261202/`. Missing FTP replies
  remain an unlocalized intermittent failure, not a confirmed decoder or
  timeout-setting defect.

### 2026-12-02 ESP32 configuration API deployment and bench checks

- USB-flashed the configuration/time API firmware at 115200 baud without a
  new flash backup, as requested. esptool identified the ESP32 and verified all
  written-image hashes before resetting it into the application.
- Live checks passed for rejected transactional updates, no-op saves, disabled
  amplifiers, zero/full-uint32 settling values, four-input alternation with
  correct labels/gains, and independent acquisition while the other amplifier
  settled. Short-delay tests checked functionality, not settled ADC accuracy.
- An isolated production LinkHub receiver, with no flight-controller connection,
  accepted 900 CSV rows including all four inputs. Verified row metadata,
  UTC epoch versus fixed UTC+1 display time, explicit rotation/partial flush,
  clean USB reboot, Wi-Fi reconnect, and complete NVS configuration persistence.
- The ESP synchronized through SNTP. Its measured clock was approximately
  405 ms ahead of the Windows host, with about 14 ms half-round-trip network
  uncertainty; this does not establish either clock's absolute UTC error.
- Restored the post-flash baseline: primary input on each amplifier at gain
  128, 100 ms sample interval, 400 ms settling, and no CSV destination. Stopped
  the temporary receiver. Raw delivery/journal, boot, clock, and test evidence
  is under `simulation/logs/loadcell_config_api_20261202/`.
  Current API and bench-test usage belong to
  [loadcell/README.md](loadcell/README.md#configuration-and-csv).

### 2026-11-25 ESP CSV launcher configuration failure

- The ESP launcher failed with HTTP 503, "Cannot flush old CSV; destination
  unchanged." The correct destination was already saved, but the helper
  unconditionally requested a new file before starting its LinkHub receiver.
  Flushing the pending file therefore prevented the receiver from starting.
- Made configuration idempotent for an unchanged destination and explicitly
  selected/verified four-input capture. Re-ran the original PowerShell command
  against the ESP: it succeeded, preserved the existing CSV filename and pending
  data, and left requested mode 4. Six focused launcher/configuration tests passed.
  Current launcher behavior belongs to
  [linkhub/README.md](linkhub/README.md#generic-csv-ingestion).

### 2026-11-25 ESP32 two/four-input capture deployment

- Built and USB-uploaded the two/four-input firmware to the same backed-up
  ESP32 at 115200 baud. esptool verified the written-image hashes.
- Live checks confirmed A/B raw readings at gain 128 in two-input mode, and
  repeated A1/B1 (gain 64), A2/B2 (gain 32) alternation in four-input mode.
  Switched 2 -> 4 -> 2 -> 4, verified invalid/missing modes return HTTP 400
  without changing configuration, and checked NTP synchronization.
- Reset over USB and confirmed four-input mode persisted and all four input
  labels returned fresh signed readings. Left the device in four-input mode.
  Evidence: `simulation/logs/loadcell_two_four_20261125/live_checks.log`.
- Native acquisition/CSV tests and all eight targeted LinkHub CSV-ingestion
  tests passed. The CSV schema is one labeled raw reading per row, shared by
  both modes; current protocol belongs to
  [loadcell/README.md](loadcell/README.md#configuration-and-csv).
- The CSV destination was unset and was not changed. Actual HTTP CSV delivery
  and physical load-cell calibration were not tested. A running receiver needs
  the updated mapping before CSV uploads are configured.

### 2026-11-25 ESP32 load-cell firmware USB deployment

- After the verified full-flash backup below, reconfirmed the same ESP32 chip
  identity through the USB serial bridge and built the sensor-only firmware.
  Network and OTA credentials were kept in the Git-ignored local header.
- Uploaded bootloader, partition table, OTA boot selection data, and application
  with PlatformIO at 115200 baud. esptool verified the written-image hashes.
  This was an application deployment, not a whole-chip erase or an eFuse write.
- Reset and captured startup. The sensor application booted and joined Wi-Fi.
  Its port-88 configuration page returned HTTP 200; the port-80 OTA page returned
  HTTP 401 without credentials and HTTP 200 with the locally configured password.
  No OTA firmware upload was performed.
- CSV destination remained unset for subsequent programmatic configuration.
  CSV delivery and physical load-cell calibration were not validated by these
  startup/HTTP checks. Startup and HTTP-check output are saved under
  `simulation/logs/loadcell_deploy_20261125/`.

### 2026-11-25 ESP32 load-cell firmware USB backup

- Identified the connected USB serial device as a CH340 bridge and confirmed
  ESP32-D0WD-V3 silicon with 16 MB SPI flash using esptool 5.1.0.
  Do not infer this board's flash capacity from the PlatformIO board default.
- A 460800-baud full-flash read aborted with "Serial data stream stopped:
  Possible serial noise or corruption." This was a transfer failure, not a
  flash write; the failed attempt was not accepted as a backup.
- Retried at 115200 baud. All 16,777,216 bytes were read in 1565.1 seconds;
  device-side digest verification matched the complete image. Independently
  checked the persisted size and SHA-256 against the saved manifest.
- Private dump, manifest, and tool log remain in Git-ignored
  `loadcell/backups/esp32-20261125T142542978053Z/`. No application flash, erase,
  eFuse writes, or restore test was performed. The device was left in its
  bootloader; resuming the old firmware requires EN/RESET or reconnecting USB.
- esptool buffered this read in RAM before writing the dump, so file growth
  could not indicate progress. The utility now relays unbuffered progress at
  5% thresholds for subsequent runs. Current backup usage belongs to
  [loadcell/README.md](loadcell/README.md#back-up-the-existing-board-over-usb).

### 2026-11-25 USB experiment console and DataFlash progress

- Ran two Start-to-Stop cycles on the test Pixhawk over native USB, without
  arming or connecting the bench motor. One browser terminal showed startup,
  camera status (no cameras connected), a saved snapshot of 1,074 parameters
  and `rawes.lua`, and the experiment save.
- With disarmed logging off, the first cycle reported no new logs. For the
  second cycle, briefly enabled `LOG_DISARMED` after the snapshot, then restored
  and verified its original value of `0`. The terminal showed 22%, 40%, and 73%
  progress, then completion. The saved `onboard-28.BIN` was 467,934 bytes,
  matching its manifest in `simulation/logs/usb_console_cycle/`.

### 2026-11-25 bench motor lease expired during experiment

- In experiment `f6e9cd32-aa00-44b4-8514-9fda4ff74d1a` (`test test`),
  LinkHub logged `motor.stop_requested` with `reason=command_expired`
  twice: 12:51:54 and 12:52:16 local time. The last commanded speeds were
  39% and 31%, respectively. Both controlled ramps reached
  `motor.stopped`. Bluetooth disconnected later, at 12:52:40.
- The shared browser terminal contained camera-status and
  experiment-status timeout messages. A failed verification can cause the
  browser to stop renewing the 2-second motor lease, but the journal does
  not record unchanged renewals or why the browser stopped sending them.
  The cause of the missed renewals was not confirmed.

### 2026-11-25 Pixhawk 6C battery voltage over DroneBridge

- LinkHub was receiving heartbeats but neither `BATTERY_STATUS` nor
  `SYS_STATUS`. Live reads showed `BATT_MONITOR=0` and `BATT2_MONITOR=0`;
  requesting a message rate alone could not enable the sensor.
- With the Holybro analog module confirmed on POWER1, set `BATT_MONITOR=3`
  (voltage only) and rebooted while disarmed with the bench motor stopped.
  After reboot, read back `BATT_MONITOR=3`, `BATT_VOLT_PIN=8`, and the existing
  `BATT_VOLT_MULT=18.18`. The analog pin and scale were not changed.
- LinkHub run `b1c2fddd-ee74-48a3-a996-53e93e522bc3` received primary
  `BATTERY_STATUS` reports of 16.377, 16.493, and 16.546 V after reboot.
  These are reported values, not a multimeter calibration.

### 2026-11-25 parameter snapshot timeout through DroneBridge TCP

- The experiment snapshot in run `069d571e-98c1-466d-b7e8-5dcdca37ff02`
  failed downloading `@PARAM/param.pck?withdefaults=1`. The canonical journal
  showed repeated MAVFTP `ResetSessions` requests without any FTP replies;
  the file-open stage was never reached. A read-only `/APM/scripts` directory
  listing reproduced the timeout. Vehicle heartbeats and ordinary telemetry
  remained healthy, and `AUTOPILOT_VERSION` advertised FTP support.
- GCS-facing `RADIO_STATUS.txbuf` was zero. The checked ArduPilot FTP reply
  implementation suppresses replies for a recent radio-buffer report below
  its threshold, but this does not prove the controller received the same
  report. As in the October investigation below, do not inject fabricated
  radio reports or increase deadlines as an assumed fix.
- Windows exposed no serial ports, so a same-controller native-USB comparison
  was unavailable. The precise cause remains unconfirmed. No reboot,
  parameter write, arming command, or firmware/script deployment was performed.
- The operator subsequently selected DroneBridge transparent protocol (5).
  Read-back confirmed that mode with the UART baud unchanged, and LinkHub
  reconnected to the same TCP endpoint. A fresh directory listing still
  timed out, with requests but no FTP replies in the journal. Transparent mode
  alone did not recover FTP; no controller reboot was performed.
- After the operator connected native USB, enumeration identified the same
  Pixhawk (`VID:PID=3162:0053`, serial `25001C001651333337363133`). Heartbeat
  discovery selected COM4 at 115200 baud. An isolated LinkHub run
  `66378b80-a663-45d2-a28c-e7b5c1838130` also timed out listing `/APM/scripts`;
  its canonical journal contained FTP requests but no replies. This rules out
  a failure confined to the TCP transport, but does not prove a particular
  controller-side cause. Bridge disconnection was not verified. The temporary
  USB service was stopped gracefully, with no reboot or parameter changes.
- An independent upstream `pymavlink` probe on the same verified native USB
  received the autopilot heartbeat from `1/1`, but did not obtain a matching
  `SYSID_THISMAV` parameter reply within five seconds. Retesting with normal
  GCS heartbeats and one-second parameter-request retries had the same result.
  The control check stopped the probe before FTP, so this is not yet an
  independent FTP-client comparison. USB was closed on both attempts; no
  reboot, parameter writes, arming, or upload occurred. The retained probe and
  its usage are documented in [tests/oneoff/README.md](tests/oneoff/README.md).
- Follow-up canonical-journal queries showed
  `PARAM_ERROR/MAV_PARAM_ERROR_DOES_NOT_EXIST` for `SYSID_THISMAV`. The probe
  had used an obsolete parameter name: this firmware exposes `MAV_SYSID`,
  which a normal LinkHub parameter read returned as 1. The initial Python
  control failures were therefore a probe mistake, not evidence of a broken
  USB parameter service. The retained probe and its usage were corrected.
- After the operator rebooted the controller, the corrected upstream
  `pymavlink.mavftp.MAVFTP` probe obtained normal parameter replies, but its
  ResetSessions and ListDirectory requests still received no FTP replies.
  Firmware reported Copter 4.7.1 with FTP capability, and `BRD_OPTIONS=1`
  did not set the FTP-disable flag. No FTP-disabled or thread-initialization
  warning was observed. The upstream generic `Fail` was its local initial
  return value after the idle timeout, not a received remote NACK.
- Direct pyserial tests bypassed both the upstream connection wrapper and FTP
  client. Sixty requests across trimmed MAVLink 2, full-length MAVLink 2, and
  MAVLink 1 received no FTP responses on COM4. Source component 191 was used
  to distinguish the USB client from LinkHub's FTP identity. The hand-encoded
  frame shapes and checksums passed upstream-decoder unit tests.
- A paired test sent requests only on USB and simultaneously observed the
  DroneBridge TCP stream without sending anything on TCP. Normal telemetry
  arrived on both, but FTP replies arrived on neither. ArduPilot's FTP source
  records the request channel in the reply and sends on that channel; this
  experiment did not support simple reply misrouting between the two links.
  An initial TCP decoder bad-prefix report occurred when joining the ongoing
  byte stream; subsequent telemetry decoded normally.
- The other positively identified native USB interface, COM5, also passed
  normal parameter reads and received no FTP responses using upstream
  pymavlink with component 191. All diagnostic connections were closed.
  The shared controller-side FTP failure remains unlocalized; the bridge
  remained physically connected throughout these post-reboot tests. No
  parameters, modes, firmware, or remote files were changed.
- The operator then connected a different, USB-only controller. Fresh
  enumeration identified COM7/COM8 with native USB `VID:PID=3162:0053`,
  serial `160031001751343131363538`. The unchanged upstream pymavlink probe
  on COM7 with source component 191 succeeded: ResetSessions was acknowledged
  and `/APM/scripts` listing completed, returning `rawes.lua` at 81578 bytes.
  All three FTP requests received replies addressed to `255/191`. This board
  also reported Copter 4.7.1, FTP capability, and `BRD_OPTIONS=1`.
  USB was closed cleanly; no parameters, modes, or remote files were changed.
  This validates the Python client and limits the unresolved failure to the
  original controller/connected-bridge setup. It does not yet distinguish an
  original-board fault from an effect of its other active link.
- Captured that USB-only controller's hardware identity and complete live
  parameter set with defaults in
  `simulation/logs/hardware_snapshot_20261125T105448Z/`. Its boot banner
  identified `Pixhawk6C-bdshot`, ArduCopter 4.7.1 (`dbe79216`), and ChibiOS
  `d103983f`; `AUTOPILOT_VERSION.board_version` was `0x00380000`. Upstream
  FTP reported 12888 expected bytes but reached EOF at 12337; the packed
  header and decoder independently agreed on all 1074 parameters and
  defaults, and the saved packed, JSON, and `.param` outputs were checked
  for consistent counts and names. The USB connection was closed.
- A later direct Python connection to DroneBridge at `192.168.9.143:5760`
  received an autopilot heartbeat and a successful `MAV_SYSID` parameter read.
  `AUTOPILOT_VERSION.uid2` did not match the captured USB-only board, so this
  was not the same controller. Upstream pymavlink sent ResetSessions and
  ListDirectory from `255/191` but received no FTP replies; its local generic
  failure is not a remote NACK. The connection reported five decoder errors
  and also decoded normal telemetry. Python closed TCP after the test. The
  network-connected controller was not otherwise uniquely identified.
- A follow-up Python test over that TCP connection issued read-only
  `MAV_CMD_REQUEST_MESSAGE` requests for `AUTOPILOT_VERSION` and `SYS_STATUS`,
  `MAV_CMD_GET_MESSAGE_INTERVAL` for heartbeat, and
  `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`. All four returned
  `MAV_RESULT_ACCEPTED` ACKs from `1/1` addressed to `255/191`; the requested
  message types were also observed. `SYS_STATUS` can be streamed independently,
  so observing it is not proof that that particular request generated it.
  The reported heartbeat interval was 1000000 microseconds. The vehicle
  heartbeat indicated disarmed, and Python closed TCP after the test.
- Both controllers reported the same flight custom build identifier
  `dbe79216`. The inspected ArduPilot checkout was exactly the
  `Copter-4.7.1` tag at commit `dbe792162d06cab66c3475fd5556bf7a120f119e`;
  no checkout change was needed.
- That source sends ordinary command ACKs on their incoming channel. FTP
  similarly records the request channel and normally sends replies on that
  channel, addressed to the request's system/component. Its duplicate-response
  cache, however, compares system, component, session and sequence but not
  channel or requested opcode, and retransmits the cached reply on its
  original channel. This is a potential cross-channel collision for identical
  client identities and request sequence numbers, not a confirmed explanation
  of these tests.
- FTP replies additionally require space for the full FTP payload and a
  recent radio `txbuf` above 33, or no radio report for over five seconds.
  Radio status is global across MAVLink channels. A normal FTP session reply
  retries indefinitely in the single shared FTP worker if it cannot be sent,
  while ResetSessions attempts its ACK once. This can affect both links, but
  the observed GCS-side radio reports do not establish that the controller
  received them or that these conditions occurred.
- A controlled simultaneous Python comparison verified matching nonzero
  `AUTOPILOT_VERSION.uid2` on native USB and DroneBridge TCP. Both links read
  `MAV_SYSID=1` successfully and reported build `dbe79216`. The USB client
  used `255/193`, the TCP client `255/194`; each client's heartbeat was
  observed forwarded to the opposite link. ResetSessions and ListDirectory
  were each sent five times per link, using the same operation sequence
  numbers but distinct client identities. Neither link received any FTP
  messages. Unique identities for these two clients did not restore FTP;
  other unknown clients cannot be ruled out. Both connections were closed.
- Further source inspection confirmed that even a short ResetSessions ACK
  must pass a transmit-space check sized for the maximum FTP payload.
  ResetSessions itself does not open the filesystem. ArduPilot records
  received radio buffer reports in DataFlash `RAD.TxBuf` when performance
  logging is active, and counts per-channel transmit-space failures in
  `MAV.tf`. Neither measurement was captured from the controller during
  these failed requests. A read-only USB check reported 380200 bytes free
  (`MEMINFO`), `BRD_OPTIONS=1`, `LOG_BACKEND_TYPE=1`, performance logging
  selected in `LOG_BITMASK=180222`, and `LOG_DISARMED=0`. The controller
  reported disarmed. These readings do not establish worker health or
  prove radio throttling; no settings were changed.
- Read-only comparisons on the original controller reproduced the stall
  outside FTP: `PARAM_REQUEST_LIST` returned zero indexed parameters in
  15 seconds each on native USB and DroneBridge TCP, while a single
  `MAV_SYSID` read succeeded on both. In the matching source, the bulk
  parameter loop and FTP both use the same global `last_txbuf_is_greater(33)`
  gate; single-parameter replies bypass it. Neither test client saw
  `RADIO_STATUS` during its window; controller-side radio state was not
  measured. USB continued to receive `RAWES_DIAG` (`DEBUG_FLOAT_ARRAY`,
  maximum payload 252 bytes, versus FTP's 254); the Lua send binding checks
  space for the full payload but does not use the radio gate.
- The independent DataFlash `LOG_REQUEST_LIST` and `LOG_REQUEST_DATA` path
  returned an existing log entry and all 90 requested bytes from offset zero
  over USB. This confirms an onboard log read and its reply path worked, not
  that the FTP worker or every filesystem path was healthy. The transfer
  session was ended and no settings or files were changed.
- The operator confirmed the SiK receiver was physically unplugged during
  the failed tests and plugged it in before the successful retest. With
  all three links connected, direct Python probes succeeded sequentially on
  SiK (COM6 at 57600), native USB, and DroneBridge TCP. Each returned a normal `MAV_SYSID`
  reply, a MAVFTP ResetSessions ACK and the first `/APM/scripts` listing
  page (`rawes.lua`, 85215 bytes; `keep_armed.lua`, 1678 bytes), and began
  streaming indexed parameters in response to `PARAM_REQUEST_LIST`
  (1068 reported). Full parameter downloads were not tested. No probe saw
  a GCS-side `RADIO_STATUS` in its window, so the recovery does not
  establish that adding SiK changed the controller's radio-buffer state.
  No settings or remote files were changed.

### 2026-10-28 repeated native-USB Lua uploads with telemetry load

- Live auto-discovery and `serial.tools.list_ports` confirmed native Pixhawk
  USB on COM5 at 115200 baud, `VID:PID=3162:0053`, serial
  `160031001751343131363538`. The controller remained disarmed throughout;
  no armed or actuator-motion test was performed.
- All 121 focused Lua/control tests passed before deploying the current
  81,578-byte `scripts/rawes.lua`. Standard `calibrate script upload` succeeded
  twice at normal telemetry load, then failed on attempt 3 with
  `MAVFTP operation failed with code 2 (errno Some(0))`.
- After reboot and safe-off verification, eight message types were requested
  at 100 Hz each. Actual pre-upload traffic was 696.6 messages/s and
  28,936 bytes/s; `LOCAL_POSITION_NED` was not emitted. During the first loaded
  upload, each of the seven emitted requested types delivered 386 messages
  over approximately 14.25 seconds (about 27 Hz each), demonstrating that
  telemetry continued during the transfer rather than assuming requested
  rates were achieved.
- Eight of ten loaded uploads succeeded. Attempts 4 and 10 failed with the
  same code-2/errno-0 response. Canonical journal sequences 2367, 21453, and
  42796 show the three failures as immediate `CreateDirectory /APM/scripts`
  negative acknowledgements, before any upload job started. These were not
  timeouts and do not establish why the controller intermittently returned
  this filesystem error. Other mkdir attempts received the expected
  `FileExists` code 8.
- All ten successful transfer jobs completed remote CRC verification with
  zero timeouts, retransmissions, or transfer NAKs. Transfer time was
  11.09-11.20 seconds normally and 14.08-14.34 seconds under telemetry load.
  Directory listings after every attempt, including failures, retained the
  complete 81,578-byte script. The CLI returned exit code 0 even for its printed
  upload failures, so outcome checks used both output and journal evidence.
- Raw measurements, command transcripts, and the canonical LinkHub journal
  are under `simulation/logs/lua_upload_stress_20261028/`, run
  `2961f1f1-7177-4afc-a843-905bb88179e0`. Original telemetry intervals were
  restored and read back. A final reboot confirmed `RAWES: loaded` and
  mode-0/disarmed status; complete canonical safe-off passed with output 9
  off and the script size verified again. No transport/upload implementation
  was changed.

#### Follow-up: existing-directory error isolation and avoidance

- Live `AUTOPILOT_VERSION` identified Copter 4.7.1, commit prefix `dbe79216`.
  Forty isolated `CreateDirectory /APM/scripts` calls, with no file uploads,
  reproduced six code-2/errno-0 failures and 34 expected existing-directory
  successes. Journal sequences 420, 428, 455, 478, 486, and 501 contain the
  six error replies. The failure does not require file transfer or heavy
  telemetry.
- The matching firmware's
  [GCS_FTP.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/GCS_MAVLink/GCS_FTP.cpp)
  calls `mkdir()` and then separately reads `errno` to translate `EEXIST`
  into MAVFTP `FileExists`. Its error handler explicitly warns that ChibiOS
  errno is not thread-local.
  [AP_Filesystem_FATFS.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Filesystem/AP_Filesystem_FATFS.cpp)
  maps `FR_EXIST` to `EEXIST`, while other filesystem calls clear errno to
  zero. This supplies a concrete firmware-side race explaining the observed
  missing error value. The exact competing thread was not traced; the
  interleaving remains a strongly supported diagnosis, not directly observed.
- Ten further uploads used the existing LinkHub upload engine unchanged,
  but first positively verified `scripts` as a directory in `/APM` and
  omitted redundant mkdir. Seven telemetry types were requested at 100 Hz,
  as in the earlier load test. All ten uploads completed CRC verification
  with zero timeouts, retransmissions, or transfer NAKs; every post-upload
  listing verified 81,578 bytes. This avoids the demonstrated trigger
  without interpreting an unspecified filesystem failure as success.
- The 121 focused Lua/control tests passed before these trials. Raw
  measurements and journal are under
  `simulation/logs/lua_upload_diagnosis_20261028/`, run
  `6f506cff-215b-48eb-becf-659e58d1c525`. Telemetry settings were restored.
  Final reboot, reconnection, script-size verification, live mode-0/disarmed
  Lua status, and complete canonical safe-off passed. No implementation
  changes were made; current client guidance belongs to
  [calibration.md](design/calibration.md#script-upload-file--script-list--script-remove-name).

#### Patched CLI acceptance

- The calibration upload workflow was changed to verify the parent listing,
  reuse an existing `scripts` directory, and create it only when confirmed
  absent. Listing failures and a non-directory `scripts` entry abort rather
  than being interpreted as absence or success.
- Related script-command failures now reach the CLI error boundary and exit
  with code 1; the REPL reports the error and remains usable. Scripting restart
  checks both `SCR_ENABLE` write results instead of printing success after a
  rejected write. Nineteen new regression cases failed against the original
  implementation; all 196 focused calibration/client/Lua/control tests passed
  after the changes. A real missing-file CLI invocation also returned 1.
- The patched, unmodified `calibrate script upload scripts/rawes.lua` command
  then succeeded in five normal-load and ten loaded trials. Seven telemetry
  types were requested at 100 Hz; actual pre-upload load was 605 messages/s
  and 24,784 bytes/s. All fifteen jobs completed CRC verification with zero
  timeouts, retransmissions, or transfer NAKs. The canonical journal confirmed
  no `CreateDirectory` request was sent. Every post-upload listing verified
  81,578 bytes.
- Artifacts are under `simulation/logs/lua_upload_fix_20261028/`, run
  `1fcc6e89-7acc-42a2-9aca-1040751994d9`. Final reboot and reconnection
  confirmed `RAWES: loaded` and disarmed mode 0. Original telemetry intervals
  were read back, full canonical safe-off passed, and the task-owned LinkHub
  was stopped. No armed or actuator-motion test was performed.

#### Firmware review: parameter acknowledgements do not prove Lua restart

- Review of the exact Copter 4.7.1 scripting source found that the stopped
  thread checks `SCR_ENABLE` only once per second. It must observe zero in
  that loop before a subsequent nonzero value triggers reload. The CLI's
  0.5-second zero interval can therefore be missed, even when both parameter
  writes are acknowledged. The upload/CRC acceptance above remains valid,
  but its restart-success messages are not evidence of fifteen reloads.
- The same run's canonical `statustext` query shows `Scripting: stopped` at
  37.435 s, followed by no restart until 112.518 s despite further successful
  uploads. Only four `Scripting: restarted` events occurred across all
  fifteen uploads. The last stop at 242.641 s was followed by fresh
  `RAWES: loaded` only after the final full reboot at 287.852 s.
- Firmware explicitly implements `SCRIPTING_CMD_STOP_AND_RESTART` by setting
  both stop and restart flags, avoiding this parameter-edge timing issue.
  That is an alternative to investigate with observed restart/load evidence;
  it is not the current calibration implementation. Deployment continues to
  require a full reboot, reconnection, live script-status verification, and
  safe-off under [calibration.md](design/calibration.md).

#### Explicit scripting restart implementation and hardware acceptance

- `_restart_scripting()` was changed to issue `MAV_CMD_SCRIPTING` with
  `param1=3` (`SCRIPTING_CMD_STOP_AND_RESTART`) instead of writing
  `SCR_ENABLE`. It refuses an armed vehicle, disabled/unreadable scripting,
  or a nonzero/unreadable `RAWES_MODE`.
- Success now requires command acceptance and fresh, ordered firmware restart,
  RAWES-load, and disarmed mode-0 messages within ten seconds. Observation
  starts at the pre-command journal cursor and uses the connection-generation
  guard. A rejected command, missing startup evidence, or reconnection is an
  explicit failure, not a reason to report success or retry the old toggle.
- Fifteen restart regressions failed against the toggle implementation.
  All 210 focused calibration/client/Lua/control tests passed after the change,
  including acknowledgement-only timeouts, out-of-order startup messages,
  disabled scripting, armed-state refusal, and generation-change rejection.
- Live no-argument discovery and board-specific USB enumeration reconfirmed
  COM5 at 115200 baud on the same native Pixhawk. The patched upload command
  completed thirteen uploads and thirteen observed Lua reloads: three normal
  trials and ten with seven telemetry types requested at 100 Hz. Actual
  pre-upload load was 612.6 messages/s and 25,495 bytes/s.
- The canonical journal confirmed thirteen `MAV_CMD_SCRIPTING` commands,
  thirteen `Scripting: restarted` events, and thirteen fresh `RAWES: loaded`
  events before cleanup reboot. No `SCR_ENABLE` writes occurred. Connection
  generation remained unchanged throughout the trials: the reloads did not
  depend on flight-controller reboots. All thirteen 81,578-byte transfers
  passed remote CRC verification with zero timeouts, retransmissions, or
  transfer NAKs.
- Raw measurements and journal are under
  `simulation/logs/lua_explicit_restart_20261028/`, run
  `7b989f2e-f7d3-45f4-a340-27e82abe6f66`. Telemetry intervals were restored,
  then the final deployment reboot/reconnection, script-size verification,
  fresh Lua startup, and full canonical safe-off passed. The controller stayed
  disarmed throughout; no actuator-motion test was performed.

### 2026-10-27 disconnected-actuator stress session

- The operator confirmed the Pixhawk remained reachable, the airframe was
  secured, and motor/servo power was physically disconnected. No-argument
  discovery identified COM5 at 115200 baud as native Pixhawk USB
  (`3162:0053`, serial `160031001751343131363538`).
- Ordinary arming was rejected by the hardware safety switch. After separate
  operator authorization, the safety switch was temporarily released through
  an acknowledged command and bounded runs used force-arm. No firmware/script
  upload, reboot, or pre-arm-check parameter change was performed.
- All ten two-second arm/disarm cycles completed with confirmed heartbeats and
  production safe-off verification. The local harness initially mistook
  verified output 9=1000 for failure; 1000 was the configured minimum and a valid
  off value. Journal evidence confirmed that first cycle; only the remaining
  nine were then executed. Do not equate motor-off exclusively with PWM zero.
- Four of five five-second passive runs completed runup, landed-state
  clearance, `ENTER_GUIDED`, quiet qualification, `ENTER_PASSIVE`, observation,
  and safe-off. The fifth entered passive successfully but failed before
  writing any observation rows. Its traceback showed a local HTTP socket
  connection timeout while posting the PID telemetry request to
  `/v1/mavlink/messages`, not a MAVLink parameter transaction timeout.
- Initial cleanup also timed out setting `RAWES_MODE=0` and reading arm state.
  The production force-disarm fallback then succeeded and verified safe-off.
  Journal timing showed passive active at 218.078 s and force-disarm sent at
  243.639 s: the requested five-second hold did not bound this failure path.
  No further armed cycles were attempted.
- The journal continued receiving passive status throughout the timeout.
  LinkHub reported one connection attempt, unchanged generation/clock epoch,
  zero reconnect failures, and zero dropped frames. The cause of the local
  HTTP connection timeouts was not established; these facts do not prove
  USB loss or the parameter-lock mechanism described below.
- Evidence: LinkHub run `2d411a64-8aaf-4c4b-bc0d-5499b5b60248` under
  `simulation/logs/linkhub/`; CLI transcript
  `simulation/logs/calibrate/hardware_stress_20261027_2025.log`; failed run
  `simulation/logs/calibrate/run_passive_20261027_212833.csv`, journal cursor
  range `v1:133214..v1:142464`. The journal was explicitly flushed and queried
  before stopping the test-owned service. Short auto-started sessions left
  empty offline journals and were not the evidence for these cycles.
- Hardware safety was restored with an accepted acknowledgement. A final
  independent `verify_safe_off()` returned no errors: disarmed ACRO, mode 0,
  flybar 1, manual swash 0, motor function 36, yaw trim 0, output 9=0.
- Follow-up identified at session end: investigate local HTTP connect stalls
  and cleanup latency before repeating armed stress tests. Disconnected tests
  establish command sequencing, not physical stability or yaw-observer tuning.

### 2026-10-27 native-USB passive timeout investigation

- Initial no-argument calibration could not start because the release LinkHub
  binary was older than source. After rebuilding, no-argument discovery selected
  COM5 at 115200 baud. COM5/COM6 were positively identified as native Pixhawk
  USB, `VID:PID=3162:0053`, serial `160031001751343131363538`.
- Diagnostic journal run `a128e395-124c-4cc7-a9e7-1230c9335342` lives under
  `simulation/logs/linkhub/`. All tests used LinkHub's JSON HTTP API; the
  production Node CLI supplied passive orchestration rather than a second
  MAVLink connection.
- Fifty sequential passive-startup parameter reads passed in 67-176 ms.
  A further 100 reads across four concurrent callers passed in 141-478 ms,
  alongside 20 acknowledged `REQUEST_MESSAGE(AUTOPILOT_VERSION)` commands
  in 37-95 ms. The service reported one connection attempt, one clock epoch,
  no reconnect failures, and zero dropped frames.
- Ordinary passive startup was rejected first by `Hardware safety switch`,
  then by `Leaning`. These were explicit negative acknowledgements, not
  transport timeouts. With the operator's secured-hardware, disconnected-drive
  confirmation and separate force-arm authorization, one five-second
  `run passive --force` completed runup, `ENTER_GUIDED`, quiet qualification,
  `ENTER_PASSIVE`, hold, and cleanup. The hardware safety switch was released
  temporarily with the acknowledged `DO_SET_SAFETY_SWITCH_STATE` command and
  restored afterward; `BRD_SAFETY_DEFLT=1` was not changed. No Lua upload or
  reboot occurred.
- A complete 1078-parameter listing showed `ARMING_CHECK` absent and
  `ARMING_SKIPCHK` present. Reading the absent name deterministically timed
  out despite retries. This name was an investigation probe, not an observed
  request from the current passive startup.
- A controlled read-only contention test, sequence range
  `(411891, 417275]`, demonstrated collateral timeouts: an absent-name read
  with a five-second deadline occupied the protocol's shared parameter lock;
  a concurrent `RAWES_MODE` read with a three-second deadline returned
  `operation_timeout` without transmitting its own MAVLink request. After
  the blocker finished, fresh `RAWES_MODE` and `ARMING_SKIPCHK` reads
  succeeded in 116 ms and 98 ms. The journal contains five absent-name
  requests, followed only then by the successful reads. This proves a local
  queue-timeout mechanism, not the cause of the originally reported
  intermittent passive failure. Existing lock-deadline behavior was unchanged.
- Canonical cleanup and shared `verify_safe_off()` passed after every passive
  attempt. Final state was disarmed ACRO, mode 0, flybar 1, manual swash 0,
  output-9 function 36, yaw trim 0, and output 9 off; hardware safety was
  restored with an accepted acknowledgement.
- Next diagnostic step: capture the exact failing JSON request and concurrent
  parameter operations during an actual intermittent passive failure. Do not
  infer USB loss from the generic HTTP `operation_timeout`, or increase
  deadlines without identifying whether time was spent queued or awaiting a
  vehicle response.

#### Post-fix validation

- Removed the protocol client's global parameter transaction lock. Reads,
  writes, batches, and full listings can overlap without a protocol-imposed
  transaction order. Replies remain correlated by target and parameter name;
  writes additionally require the requested numeric value, while preserving
  ArduPilot's native reply type. Stale same-name values no longer falsely
  confirm writes. Retry intervals and operation deadlines were not increased.
  The current contract is owned by [design/linkhub.md](design/linkhub.md).
- The new unrelated-parameter regression failed on the original code and
  passed after the change. All 155 Rust workspace tests passed, including
  coverage of missing single/batch reads and writes, stalled listings,
  overlapping same-name reads, out-of-order same-name write replies, stale
  values, native type preservation, and unchanged deadlines. The release
  binary was rebuilt before hardware validation.
- Post-fix journal run `bc2f2b65-7bbc-4f51-836f-103f5051604b` is under
  `simulation/logs/linkhub/`. Five repetitions of the original contention
  reproducer all passed: `RAWES_MODE` succeeded in 32-117 ms while the absent
  name remained pending for its original five-second timeout. In the first
  repetition, sequence range `(30505, 35500]`, the healthy request was sent
  208 ms after the absent-name request and answered at 254 ms, before the
  absent-name retries at one-second intervals.
- A further 100 parameter reads across four concurrent callers all passed
  while another absent-name read was active: 71-100 ms, median 92 ms.
- After fresh operator confirmation that the mechanism remained secured with
  hazardous drive power disconnected, one additional five-second forced
  passive run completed runup, GUIDED entry, quiet qualification, passive
  capture, hold, and cleanup while six sequential absent-name probes were
  deliberately active. Only those six expected absent-name probes timed out;
  the production passive controller and its cleanup completed successfully.
- Post-fix service status still reported one connection attempt, one clock
  epoch, zero dropped frames, and no link error. Canonical safe-off was
  verified and the temporary safety release was restored with an accepted
  acknowledgement. `BRD_SAFETY_DEFLT` remained 1; no reboot or Lua upload was
  performed.
- This fixes the demonstrated collateral timeout and passes a passive retest
  under contention. It does not prove that every previously reported random
  timeout had this cause; retain the exact request and journal evidence if
  another intermittent failure occurs.

### 2026-10-27 verified automatic DroneBridge UDP cleanup

- The operator authorized working around the missing DELETE response by
  querying the client list afterward, retaining the exclusive clear-all policy.
  LinkHub now supports the opt-in `--dronebridge-url` lifecycle described in
  [LinkHub architecture](design/linkhub.md#exclusive-dronebridge-udp-lifecycle).
- The development binary's managed `test-connection` registered through UDP,
  logged the expected two-second cleanup response timeout, then confirmed
  `udp_connected=0`, `udp_clients=[]` and exited successfully.
- Two isolated service cycles on HTTP port 9001 both reached ready with
  flight-controller target `1/1`. Bridge client-list reads confirmed registrations
  `192.168.9.148:49667` and `192.168.9.148:63281`, respectively.
- Both services were stopped using calibration's production `_stop_process()`
  helper (Windows Ctrl+Break). Each logged the expected timeout warning,
  verified an empty client list, and exited with code 0. Independent reads
  confirmed an empty list after each stop.
- Canonical journal runs `257f31ba-7cfe-4efb-b485-de510675c2b7` and
  `e17d6b72-6bc4-4ba5-9d49-2902e977884f` live under
  `simulation/logs/linkhub_udp_lifecycle_check/`. Native `linkhub query types`
  confirmed each cleanly flushed journal contains one TX GCS heartbeat and
  three RX frames. No flight-controller commands, parameter writes, firmware
  uploads, or reboots were performed; complete safe-off was not checked.
- All 70 LinkHub application tests and eight focused Python process-lifecycle
  tests passed. The existing main LinkHub service was not stopped or replaced.

### 2026-10-27 DroneBridge UDP cleanup API investigation

- The operator selected exclusive UDP-client ownership, authorizing clear-all
  cleanup rather than targeted removal. DroneBridge exposes
  `POST /api/settings/clients/udp` to add a client and
  `DELETE /api/settings/clients/clear_udp` to clear all clients, including the
  saved target; no per-client HTTP removal route was found.
- One authorized DELETE to `192.168.9.143` timed out after five seconds with
  no HTTP response bytes. A subsequent read of `/api/system/stats` succeeded
  and confirmed `udp_connected=0`, `udp_clients=[]`.
- `/api/system/info` identified the installed firmware as 2.4.1 stable,
  build 23. At investigation time, v2.4.1 was the latest published release.
  Its `settings_clients_clear_udp_get()` handler and the current upstream
  master handler clear the list but return without sending an HTTP response.
- The initial investigation paused lifecycle automation at that API failure;
  the subsequently authorized and verified handling is recorded above.
  No firmware upload, reboot, or flight-controller command was performed.

### 2026-10-27 DroneBridge UDP connection verification

- The initial no-argument calibration scan found no serial ports and stopped
  its automatically started LinkHub. No native USB connection was available
  during that scan.
- With the operator's authorization to test the bridge at `192.168.9.143`,
  the development LinkHub binary's UDP connection check sent one GCS heartbeat
  to port 14550 and received a heartbeat from bridge component `1/68`.
- An isolated LinkHub on HTTP port 9001 then used
  `udp:192.168.9.143:14550`. It reached `ready` with flight-controller target
  `1/1`, disarmed ACRO, no dropped frames, and no transport errors.
- Canonical journal run `ec61c185-2799-473d-b89b-7aed9dff69e5`, under
  `simulation/logs/linkhub_udp_connection_check/`, was flushed and inspected
  with `linkhub query types` and `armed`. The first 26 seconds contained
  166 MAVLink frames; all 27 TX frames were GCS heartbeats. No commands,
  parameter writes, bridge configuration changes, or actuator operations
  were performed. The complete safe-off invariant was not checked.
- This PC's LAN IP for the bridge was `192.168.9.148`. A manual DroneBridge
  UDP client entry for a local listener would therefore use
  `192.168.9.148:14550`; remote-peer mode registered automatically without
  that manual entry. The isolated verification service was stopped afterward.
- All 62 LinkHub application tests passed, including UDP transport and
  existing TCP regressions. Current setup instructions and UDP semantics
  are owned by [LinkHub README](linkhub/README.md) and
  [LinkHub architecture](design/linkhub.md#udp-transport).

### 2026-10-27 hardware neutral-trim update

- The operator authorized live trim writes and confirmed the hardware was
  secured with clearance for swash movement.
- Connected through the Python HTTP client at `http://127.0.0.1:8999`;
  LinkHub reported `serial:COM4:115200`, target `1/1`.
- The shared safe-off check passed before writing. Set `SERVO1_TRIM`,
  `SERVO2_TRIM`, and `SERVO3_TRIM` from 1517 to 1378 and confirmed each
  parameter by readback. Saved hardware defaults match.
- Applied the canonical safe-off helper after the writes; verification
  confirmed disarmed ACRO, mode 0, flybar passthrough, automated swash,
  DDFP mapped at output 9, zero yaw trim, and output 9 off.
- Five fresh servo-output samples all showed S1/S2/S3 at 1378 us and output
  9 at 1000 us. Collective endpoints remained 1200/1557 us and cyclic
  authority 1000 cdeg.
- This was a stationary neutral check only. No armed test, full-travel sweep,
  blade-pitch measurement, Lua upload, or reboot was performed. Mechanical
  clearance across the collective/cyclic envelope remains unverified.

### 2026-10-22 disarmed cyclic neutral-pulse diagnosis

- Auto-detected through the existing LinkHub at `http://127.0.0.1:8999`,
  `tcp:192.168.9.143:5760`, target `1/1`. Initial state was disarmed ACRO,
  `RAWES_MODE=0`, S1/S2/S3 at 1517 us and output 9 at 1000 us.
- With the operator's explicit secured-hardware authorization, the production
  Swash panel held +roll at the configured limit, zero pitch, and 50%
  collective. No travel limits were changed and the vehicle was not armed.
  RC/servo telemetry was temporarily requested at 100 Hz, then restored to
  the observed baseline 10 Hz.
- Canonical journal run `aec19b50-cf44-4e99-834e-98a2f720529c`,
  sequence range `(1421080, 1430249]`, contains 758 RC and servo samples over
  8.053 seconds of settled hold. All 12 transmitted `RAWES_RLL` commands were
  1.0; their gaps remained below the 3-second watchdog.
- RC1 nevertheless alternated between 1900 us (692 samples) and neutral
  1500 us (66 samples). S1 alternated between 1428 and 1515 us, S2 between
  1515 and 1601 us, while S3 stayed at 1515 us. S1 had 122 neutral samples.
  The live `RC_OVERRIDE_TIME` was 3 seconds, not a short expiry.
- Source and an all-writes Lua regression reproduced the cause:
  `run_collective_setup()` wrote RC1/RC2 neutral first and the requested cyclic
  later in every valid tick. Checking only the mock's final channel values
  had hidden these intermediate writes. The local correction moves neutral
  writes into the failure branch; valid ticks write only their final target.
- Stop returned the vehicle to canonical safe-off, with S1/S2/S3 at 1517 us
  and output 9 at 1000 us. The corrected Lua and passive-control tests passed
  (58 tests), including the all-writes regressions that failed before the fix.
- Windows initially reported no serial ports. Later, LinkHub changed to
  `serial:COM4:115200`; COM4/COM5 were positively identified as native Pixhawk
  USB, `VID:PID=3162:0053`, serial `25001C001651333337363133`.
  Read-only listing showed `rawes.lua` at 85132 bytes and `keep_armed.lua` at
  1678 bytes; the corrected local script is 85215 bytes. The operator chose
  manual deployment and subsequently reported the update completed; the agent
  did not upload or reboot. A post-deployment repeat of the same hold remains
  necessary; do not infer hardware verification from the local regression.

### 2026-10-22 script-upload timeout over network bridge

- No-argument calibration connected through the existing LinkHub at
  `tcp:192.168.9.143:5760`, target `1/1`. Windows reported no serial ports.
  The DroneBridge API reported firmware 2.4.1, build 23, and UART 1500000 baud.
  Upload-path policy is owned by [calibration.md](design/calibration.md).
- Node.js queries against the running LinkHub and its canonical journal
  showed the failed uploads stopping at `CreateDirectory /APM/scripts`,
  before any upload job existed. Each operation sent four requests without
  receiving a matching reply.
- Read-only `ListDirectory` probes with source components 190 and 0 also
  received no replies. The transmitted MAVFTP frame matched the standard
  CRC extra (84); a full-length, untruncated MAVLink 2 listing request did
  not recover responses either. Ordinary parameter reads and the vehicle's
  advertised MAVFTP capability worked.
- With the operator's confirmation that the hardware was secured, calibration
  first verified safe-off, then a LinkHub command rebooted the Pixhawk.
  Reconnection was confirmed by a new vehicle clock epoch. The post-reboot
  directory listing still timed out. One delayed NAK for an earlier directory
  creation was observed; this was not a successful listing or upload.
- DroneBridge's GCS-facing `RADIO_STATUS.txbuf` was consistently zero.
  ArduPilot's FTP reply path checks radio buffer availability, but these
  observations do not prove that the flight controller received those same
  reports. Do not treat this as an established cause or inject fabricated
  buffer reports as a fix.
- No script was uploaded or replaced. Final `calibrate disarm` verified the
  full canonical safe-off invariant, including output 9 at 1000 us.
  Next isolation step: compare a directory listing over verified native USB
  with the network path before changing upload deadlines or transfer logic.

#### Second-controller USB comparison

- The operator connected a second Pixhawk for testing. Native USB enumerated
  as COM7/COM8, `VID:PID=3162:0053`, serial `160031001751343131363538`.
  Heartbeat-based discovery selected COM7 at 115200 baud. An isolated instance
  of the same release LinkHub binary served port 9000; the original TCP
  instance on port 8999 was left untouched.
- Node.js calls to the isolated Rust HTTP API successfully listed
  `/APM/scripts` (`rawes.lua`, 80512 bytes) and created the already-existing
  scripts directory (`created=false`, the expected successful result).
- A disposable 98304-byte non-Lua file under `/APM` uploaded successfully in
  15.187 seconds, including the upload engine's remote CRC verification.
  All 415 requests completed with zero retries or timeouts; a directory
  listing confirmed the exact file size. The temporary remote file and
  transfer record were removed afterwards.
- The installed Lua script was not changed, no parameters or modes were
  written, and the test controller remained disarmed in ACRO. The temporary
  USB LinkHub was stopped after the check.
- This validates the current Rust directory and upload implementation on
  native USB. Because the USB test used a second controller, it does not yet
  distinguish a network-bridge fault from an FTP problem on the original
  controller. A same-controller USB/TCP comparison is still needed.

#### Same-controller USB/DroneBridge comparison

- The operator then connected the original controller simultaneously over
  native USB and DroneBridge. USB enumerated as COM4/COM5,
  `VID:PID=3162:0053`, serial `25001C001651333337363133`; heartbeat discovery
  selected COM4 at 115200 baud. Its first USB directory listing also timed out,
  although USB parameter reads worked.
- At the operator's request, canonical safe-off was verified and the controller
  rebooted over USB. Following reconnection, a USB listing succeeded:
  `rawes.lua` was 80595 bytes and `keep_armed.lua` was 1678 bytes.
- A fresh isolated LinkHub connection to DroneBridge then timed out on the
  same directory listing. After 85 focused Lua/control tests passed through
  the canonical pytest CLI, the original calibration upload command was
  retried over verified USB. It again failed before an upload job started;
  both services' transfer registries were empty.
- This sequence shows that USB FTP can recover after reboot and later become
  unresponsive after a network-side FTP attempt. It is consistent with a
  shared flight-controller FTP worker being blocked, but does not establish
  the precise blocking condition. No Lua file was replaced.
- Post-reboot cleanup verified the full safe-off invariant, including output
  9 at 1000 us; final USB and TCP observations both showed disarmed ACRO.
  Temporary diagnostic LinkHub instances were stopped. The remaining physical
  isolation test is USB with DroneBridge disconnected from the controller.

#### Collective watchdog and cleanup parameter timeouts

- A later disarmed collective run reported a MAVLink timeout and failed to
  confirm `RAWES_MODE=0` during cleanup. The active service was connected
  through DroneBridge. Live Lua status subsequently reported mode 0, disarmed.
- Canonical journal evidence in run
  `37727958-4592-42c5-a5f9-d259ca543ebc` showed a single `H_YAW_TRIM` read
  at sequence 145445 with no matching reply. A subsequent read at 153618
  received the zero-valued reply at 153670. The Rust single-parameter read
  and write transactions had no retransmission, unlike command transactions.
- A complete subsequent `calibrate disarm` verified the canonical safe-off
  invariant, including `RAWES_MODE=0`, `H_YAW_TRIM=0`, and output 9 at 1000 us.
  No armed or collective motion test was started during this diagnosis.
- This parameter-loss finding is separate from the earlier MAVFTP
  `FailErrno` code 2 with errno 0; an unspecified filesystem error must not
  be treated as proof that a directory already exists.
- Single-parameter read/write retries were added in the protocol crate, sharing
  the original operation deadline. Three regression tests first reproduced the
  missing retries; all 71 protocol unit tests then passed with the fix.
  The release binary was rebuilt and, with operator approval, LinkHub restarted
  on the same TCP connection. Its readiness check and full canonical safe-off
  verification passed. A further 24 read-only checks of `RAWES_MODE` and
  `H_YAW_TRIM` all returned zero over TCP. No collective or armed retest was
  performed. The fixed service was subsequently stopped at the operator's
  request, and its process exit was confirmed.

### 2026-10-15 direct-USB Lua deployment and observable uploads

- Auto-detection selected `COM5` at 115200 through LinkHub. Windows and
  LinkHub both reported the Pixhawk 6C identity `VID:PID=3162:0053`, serial
  `160031001751343131363538`; the vehicle was disarmed in ACRO.
- The first 80,512-byte `rawes.lua` upload hit the old synchronous 60-second
  HTTP/MAVFTP deadline and left a zero-byte remote file. LinkHub uploads were
  moved to background `ftp_upload` transfer jobs with progress, retry/loss
  statistics, cancellation, a progress-resetting stall deadline, and remote
  CRC verification. The Python client now starts and polls that job.
- After rebuilding and restarting LinkHub, the standard calibration upload
  completed and `/APM/scripts/rawes.lua` listed at 80,512 bytes. The scripting
  engine was restarted, the Pixhawk was rebooted, and no-argument auto-detection
  reselected the same direct-USB interface.
- Final cleanup verified canonical safe-off: disarmed, ACRO, `RAWES_MODE=0`,
  `SERVO9_FUNCTION=36`, `H_YAW_TRIM=0`, `H_FLYBAR_MODE=1`, `H_SV_MAN=0`, and
  output 9 off. Live `DEBUG_FLOAT_ARRAY` traffic after reboot confirmed the Lua
  script was running.

### 2026-10-07 DroneBridge ESP32-C6 Wi-Fi telemetry link

Plugged in an official DroneBridge for ESP32 board (HW v1.2, ESP32-C6, firmware
v2.4.1, USB `VID:PID=303A:1001`, COM7, MAC `10:BD:A3:90:B4:9C`). It was already
wired to the Pixhawk telemetry port: its settings showed MAVLink protocol, UART
57600, GPIO TX 21 / RX 2 / RTS 22 / CTS 23, and its stats counted decoded
MAVLink messages from the autopilot. The Pixhawk side read
`SERIAL1_PROTOCOL=2, SERIAL1_BAUD=57` and the same for `SERIAL2`.

- The factory access point is `192.168.2.1`, which collides with the bench LAN
  (`192.168.2.0/24`, router `192.168.2.1`). The board's Gateway IP was changed to
  `192.168.4.1` once, from the web UI over a phone. The SSID stays
  `DroneBridge for ESP32` (default password `dronebridge`).
- The PC joins the access point with a manual-connect Wi-Fi profile; the ESP's
  web UI/API is `http://192.168.4.1` and its MAVLink is TCP 5760 / UDP 14550.
  LinkHub connects with `--connection tcp:192.168.4.1:5760` (serial discovery does
  not apply). Windows needs Location services enabled for desktop apps before
  `netsh wlan` can scan.
- The ESP injects its own HEARTBEAT (component 68, `MAV_TYPE_ONBOARD_CONTROLLER`,
  autopilot INVALID) and RADIO_STATUS. LinkHub used to let any non-GCS heartbeat
  retarget the link and overwrite mode/armed state, so status flipped to
  `1/68`, STABILIZE and ACTIVE. Fixed: only autopilot heartbeats update link
  status, and the Python client and UI leave non-autopilot heartbeats out of
  vehicle state.
- Read-only verification over Wi-Fi: status ready with target `1/1`, ACRO,
  disarmed; capabilities, `MAV_SYSID` and `SERIAL*` parameter reads; about
  38 kbit/s received with no dropped frames. Station RSSI was weak (-89 dBm), so
  expect range limits; no arming, parameter write or Lua upload was done over
  this link.
- The ESP is on the Pixhawk's `SERIAL2` (TELEM2). At 57600 baud the UART was
  nearly saturated by the ~38 kbit/s stream, so both ends were raised to 460800
  (later raised again to 921600 and then 1500000, see below):
  `SERIAL2_BAUD=460` on the Pixhawk and `baud=460800` in the ESP settings
  (`POST /api/settings` with the form's fields, which saves and reboots the
  board). Gotchas: ArduPilot applies a `SERIALn_BAUD` change only after a reboot
  (the write is accepted and the old speed keeps running), and the ESP is
  powered from the Pixhawk telemetry connector, so rebooting the Pixhawk also
  reboots the ESP and drops its Wi-Fi; rejoin with `netsh wlan connect`.
  Order used: write the Pixhawk parameter, reboot the Pixhawk through LinkHub,
  then set the ESP baud over Wi-Fi (the web UI works independently of the UART,
  so the link is always recoverable). After this the link recovered with no
  dropped frames, 1078 parameters downloaded in about 7 s, and the vehicle was
  disarmed in ACRO with `RAWES_MODE=0`, `H_FLYBAR_MODE=1`, `H_SV_MAN=0` and
  `SERVO9_FUNCTION=36`. `SERIAL1_BAUD` stayed 57.
- File and log downloads over this link (460800 baud, RSSI about -90 dBm).
  First attempt, with the old lock-step MAVFTP read and whole-suffix DataFlash
  re-request: log 17 (1,495,040 B) took 155 s over DataFlash with about 37%
  duplicate packets, and MAVFTP ran at about 2.4 KB/s and then failed with
  `NAK Fail` because the previous download never sent `TerminateSession` and
  ArduPilot refuses to open a new file while a session was active in the last
  3 s (`GCS_FTP.cpp`). Under load about 1.4% of autopilot frames were lost, in
  bursts, and the ESP's own frames about 7%. The ESP also injects its own
  heartbeat (component 68, autopilot INVALID), which LinkHub now ignores for
  target, mode and armed state.
- After moving downloads to transfer jobs (`BurstReadFile`, pipelined hole
  repair, selective DataFlash re-request, `TerminateSession` always sent; see
  [linkhub/README.md](linkhub/README.md#transfers)): MAVFTP 1,495,040 B in
  39 s (about 38 KB/s, close to the 46 KB/s wire limit) with CRC verified; the
  DataFlash download of the same log in 44 s (34 KB/s); the two files were
  byte-identical (SHA-256). Cancelling a transfer mid-way and starting a new
  one immediately works. With FTP and DataFlash running at once both files
  were still identical (FTP 41 s, log 82 s, i.e. about 36 KB/s aggregate) and
  the engines repaired 5 and 16 gaps with 0 duplicate packets. The vehicle
  stayed disarmed.
- Wire rate at 460800: while downloading, LinkHub's `received_bytes` averaged
  about 43.4 KB/s against the 46.08 KB/s UART ceiling (460800 / 10 bits), so
  that link was UART-bound. Idle telemetry was about 5 KB/s.
- Raised to **921600** (`SERIAL2_BAUD=921`, ESP `baud=921600`, same order as
  above; the ESP's `POST /api/settings` takes the full settings JSON from
  `GET /api/settings` with `baud` changed). Link recovered with 0 dropped
  frames, vehicle disarmed in ACRO, safe-off parameters unchanged. Same log 17,
  byte-identical every time: MAVFTP 25 s (59.5 KB/s, was 38), DataFlash 27 s
  (56.1 KB/s, was 34), both at once FTP 29 s and log 59 s (was 41 s and 82 s;
  13-17 timeouts each and 14-49 gaps, all repaired, 0 duplicates). Wire rate
  averaged about 71-73 KB/s, only about 78% of the new 92 KB/s UART ceiling, so
  the UART is no longer the bottleneck (Wi-Fi at about -90 dBm and the ESP are
  the likely limit). Not tried: 1500000 baud, or RTS/CTS flow control (the ESP
  settings expose `gpio_rts`/`gpio_cts`; the Pixhawk side is `BRD_SER2_RTSCTS`,
  currently 2 = auto).
  I expected ArduPilot's one-`LOG_DATA`-per-400-Hz-tick limit to cap DataFlash
  near 36 KB/s on a link without flow control, but it reached 56 KB/s, so that
  limit does not apply to this build or link.
- Raised again to **1500000** (`SERIAL2_BAUD=1500`, ESP `baud=1500000`), same
  procedure; the ESP took about 40 s to rejoin Wi-Fi after its reboot. Link
  recovered with 0 dropped frames and the vehicle stayed disarmed in ACRO with
  safe-off parameters unchanged. Same log 17, byte-identical every time: MAVFTP
  17 s (85.8 KB/s), DataFlash 23 s (64.7 KB/s), both at once FTP 22 s and log
  38 s (the log needed 137 gap repairs; 0 duplicates). MAVFTP wire rate averaged
  about 109 KB/s of the 150 KB/s UART ceiling (73%). Speed by baud for the
  same log, MAVFTP / DataFlash alone: 460800 38 / 34 KB/s, 921600 59.5 /
  56 KB/s, 1500000 85.8 / 64.7 KB/s. DataFlash scales less and loses more
  frames under contention at 1.5M. Left at 1500000. To revert: set the ESP
  baud first or last as above; the Pixhawk side is `SERIAL2_BAUD` (921 or 460).
- High telemetry rates at 1500000 baud (`PUT /v1/mavlink/message-rates`, measured
  from the journal's frame sequence numbers, the sender's `time_boot_ms` and
  LinkHub's arrival time). Starting streams are about 25 Hz for `ATTITUDE`,
  `ATTITUDE_QUATERNION`, `ATTITUDE_TARGET` and `SERVO_OUTPUT_RAW` (4.9 KB/s on
  the wire). Stepping the rates up: 50 Hz, then 3 messages at 100 Hz (15 KB/s),
  then up to 200 Hz (33 KB/s), then up to 300 Hz for 30 s (64 KB/s, 43% of the
  UART): 0 of 45,940 autopilot frames missing, 0 dropped frames, and the
  autopilot emitted at a steady interval (no gaps). The vehicle rejects a
  400 Hz request (`MAV_RESULT_DENIED`) and a 300 Hz request is delivered as
  333 Hz because the interval rounds to 3 ms. One earlier 200 Hz run lost
  0.7% in a single stall of about 150 ms; two later runs at the same rate lost
  nothing. Arrival at LinkHub is bursty (the ESP batches): per-message delivery
  delay above the best case was p99 about 32 ms at 333 Hz, 57 ms at 200 Hz and
  140 ms at the 25 Hz default, so use `time_boot_ms`, not arrival time, for
  timing. With a DataFlash download running at the same time the autopilot
  itself cut the 300 Hz streams to about 56 Hz (hundreds of missed emissions,
  gaps up to about 300 ms, 0.6% frames lost) while `LOG_DATA` took about
  97 KB/s, so high-rate telemetry is only smooth when no bulk transfer is
  running; the UART was at about 69% then, so this is the autopilot's own
  scheduling, not the wire.
- Gotcha: every `MAV2_*` stream parameter is 0 on this vehicle (4.7.1 names
  them `MAVn_*`, not `SRn_*`), so the starting streams are requested at
  runtime by something other than LinkHub and are not restored by a `null`
  (vehicle-default) rate; `null` turned the streams off until the next
  reboot. Restore them with explicit rates, or reboot.
- Yaw rate-PID telemetry (`PID_TUNING`, axis `PID_TUNING_YAW`): ArduPilot only
  sends it for axes enabled in `GCS_PID_MASK` (bit 2 = yaw, value 4; it was 0),
  and then it must be requested with `PUT /v1/mavlink/message-rates`
  (`{"PID_TUNING": 50}`). It arrived at the requested rate (50 Hz: 502 frames in
  10 s, 200 Hz: 1994) for about 2.3 KB/s per 50 Hz of extra wire, with fields
  `desired`, `achieved`, `FF`, `P`, `I`, `D`, `SRate`, `PDmod`. Disarmed on the
  bench `desired` held at about 0.945 rad/s (a heading error), `achieved` was
  gyro noise around 0 (+/-0.004), `P` equalled `ATC_RAT_YAW_P` (0.18) times the
  error, and `FF`, `I` and `D` were 0, so this only proves the path; the yaw
  loop needs an armed run with the motor to be informative. The mask was
  restored to 0 and the message turned off (`0` Hz) afterwards.
- Yaw PID telemetry is now a default: `hardware/rawes_hardware_defaults.parm`
  sets `GCS_PID_MASK` to 4 (yaw only) and calibrate's shared observation loop
  (`watch`, `run`) requests `PID_TUNING` at 4 Hz. `GCS_PID_MASK` was written to 4
  on the vehicle (it persists; `config fix` would also write it). Check:
  `calibrate watch attitude --duration 12` produced 54 `PID_TUNING` frames in
  13.3 s (3.99 Hz), axis yaw only. The 4 Hz request is a runtime interval, so it
  lasts until the Pixhawk reboots and is re-sent by the next calibrate
  observation; it is not restored at the end of a run.

### 2026-10-06 Typed-MAVLink LinkHub verification on bench hardware

Pixhawk native USB (`VID:PID=3162:0053`, serial `160031001751343131363538`,
COM5/COM6), ArduCopter 4.7.1, with the swash servos and the output-9 yaw motor
disconnected and no battery connected (so arming needs `--force`). The running
LinkHub service was replaced after flushing its journal: stopped, release binary
rebuilt, restarted with the same arguments (`serve --connection auto --baud 115200
--port 8999`). The service now speaks the typed-enum JSON contract
([design/linkhub.md](design/linkhub.md#mavlink-value-representation)).

Read-only checks passed: typed link and component status, capabilities, the full
1,078-parameter list, MAVFTP listing of `/APM/scripts`, `calibrate status`, and
`linkhub query` (`armed`, `statustext`, `param`, `show --json`) on the recorded
journal. No frames were dropped.

`run passive --duration 8` without `--force` was refused by ArduPilot:
`Arm: Hardware safety switch` and `Arm: Compass not calibrated`
(`BRD_SAFETY_DEFLT=1`); the cleanup left the vehicle disarmed in ACRO with the full
canonical safe-off state verified. `run passive --duration 8 --force` then passed:
arm accepted, `Runup Complete`, `ENTER_GUIDED` and `ENTER_PASSIVE` (`MAV_CMD_USER_1`
and `USER_2`) accepted, 200 observation rows, disarm accepted, and safe-off
verified again (`H_YAW_TRIM` returned to 0).

Findings: `SYSID_THISMAV` does not exist on 4.7.1 (the parameter is `MAV_SYSID`),
so it is not a valid "parameters ready" probe. `calibrate status` missed the
1 Hz HEARTBEAT on a busy link because `calibrate.messages.read_one` treated
LinkHub's early empty long-poll as a timeout; it now polls until its deadline.
The service was later redeployed with the dialect generated from ArduPilot's own
Copter-4.7.1 definitions; the read-only checks were repeated on that build, the
armed run was not.

### 2026-10-06 ArduCopter 4.7.1 passive-run verification

The flight controller was updated from ArduCopter 4.7.0 beta
(`97775f82`) to official ArduCopter 4.7.1 (`dbe79216`). Live
`AUTOPILOT_VERSION` reported `flight_sw_version=0x040701FF`.

With actuators unplugged, the shared TypeScript CLI successfully completed:

```text
.\rawes run passive --duration 8
```

The LinkHub journal from cursor `v1:332692` showed normal arm acceptance,
channel-8 interlock assertion, ArduPilot `Runup Complete`, accepted
`ENTER_GUIDED` and `ENTER_PASSIVE` commands, repeated `passive_hold` commands
for the bounded run, then canonical cleanup. Final live state was disarmed
ACRO with `RAWES_MODE=0`, neutral swash outputs, `SERVO9_FUNCTION=36`, and
output 9 at 1000 us.

The preceding 4.7.0-beta attempt armed after the Lua channel-8 low-override fix
but never emitted `Runup Complete`, so the required passive-start gate timed
out. The same gate succeeds on the documented 4.7.1 hardware firmware.

### 2026-10-06 LinkHub telemetry-radio discovery verification

Connected the FTDI telemetry radio on COM6 (`VID:PID=0403:6015`, serial
`D30IKLCCA`) and started the rebuilt LinkHub service on port 8999 without a
baud restriction. LinkHub opened COM6 once, rejected 115200 after the expected
read timeout, changed the same open handle to 57600, and received a heartbeat.
Live status reported `serial:COM6:57600`, `ready=true`, no current error, and
zero consecutive failures. A three-second health sample received 336 MAVLink
messages and 13,707 bytes.

The vehicle was observed disarmed in ACRO. This was a read-only,
ground-service verification: no arming command, parameter write, or Lua
deployment was performed. Lua was not uploaded through the FTDI/telemetry
radio, and the complete canonical safe-off parameter set was not reverified
over this lower-bandwidth connection.

### 2026-10-06 Lua deployment through LinkHub

Ran the focused Lua unit surface before deployment: 63 tests passed. Attached
the calibration client to the existing LinkHub service on port 8999. LinkHub
auto-discovery selected `serial:COM4:115200`; both LinkHub and
`serial.tools.list_ports` identified it as native Pixhawk USB
(`VID:PID=3162:0053`, serial `25001C001651333337363133`, location
`1-5:x.2`). The paired COM5 interface reported the same board identity.

Uploaded `scripts/rawes.lua` through LinkHub MAVFTP and verified the remote
`/APM/scripts/rawes.lua` size as 78,806 bytes. Rebooted the flight controller
through LinkHub and allowed automatic reconnection. Post-reboot status showed
the vehicle disarmed in ACRO with `RAWES_MODE=0`, `SERVO9_FUNCTION=36`, and
output 9 at 1000 us. The common disarm cleanup then verified the complete
canonical safe-off state: disarmed, ACRO, `RAWES_MODE=0`, `H_FLYBAR_MODE=1`,
`H_SV_MAN=0`, `SERVO9_FUNCTION=36`, `H_YAW_TRIM=0`, and output 9 at 1000 us.

### 2026-10-06 LinkHub throughput deployment record (preserved factual content)

Rebuilt the LinkHub release binary and restarted only the ground-side service
with its existing arguments: `serve --connection auto --baud 115200 --port 8999
--data-dir E:\repos\windpower\simulation\logs\linkhub --static-dir
E:\repos\windpower\linkhub-ui\dist --no-cache`. Flushed the old journal through
`POST /v1/journal/flush` before stopping its process.

Read-only status checks before and after restart reported `base_mode=81`
(disarmed). Automatic discovery reacquired `serial:COM5:115200`; the new
status exposed approximately 41.9 kbps RX and 168 bps TX. No vehicle reboot,
arming command, parameter write, or Lua deployment was performed. Full
canonical safe-off was not reverified during this service-only operation.

### 2026-10-05 — ground-owned passive handoff

Historical evidence retained from the 2026-10-05 bench validation showed that
current ground-owned passive startup removed the large GUIDED-entry swash step.
In the retained run evidence, the vehicle reached runup complete, cleared
landed state in ACRO, entered GUIDED_NOGPS, passed the quiet-rate gate, and
acknowledged passive hold. The first samples showed only very small swash and
quaternion error, while later spread increased gradually rather than as a step.

This evidence is why [design/arming.md](design/arming.md) now treats the
current passive route as the canonical startup path.

### 2026-10-05 — runtime yaw-output remap failure

Historical evidence retained from the same investigation showed that passive
hold could generate nonzero yaw-controller demand while
`SERVO_OUTPUT_RAW.servo9_raw` stayed at zero after a runtime
`SERVO9_FUNCTION=36` write. The retained source-level conclusion was that the
parameter write changed stored configuration but did not rebuild Copter's live
function-to-channel map.

This evidence is why current code and docs keep `SERVO9_FUNCTION=36` configured
at boot instead of transferring motor ownership during the handoff.

### 2026-10-05 — disconnected yaw-actuator observations

Historical disconnected-actuator runs showed that:

- the internal Motor4/DDFP command path could respond to yaw motion even when a
  disconnected output did not show a useful physical waveform on output 9;
- a stationary body could still accumulate yaw trim when held-heading error
  remained large;
- the stationary LinkHub UI bench route needed an explicit zero yaw-trim seed
  before passive capture.

These observations are the historical basis for the current rule in
[design/arming.md](design/arming.md): the stationary LinkHub UI bench route
must send `ENTER_PASSIVE.param1 = 0`.

### 2026-10-05 — orientation-dependent GUIDED entry transient

Historical evidence retained from a stationary run near a nose-down attitude
showed that a ground-side `DO_SET_MODE` transition could create a transient
GUIDED level-target window before the first ground target arrived. The retained
telemetry showed `ATTITUDE_TARGET` moving toward level and a large swash step
while the body itself stayed still.

This is the historical basis for the current Lua-handled `ENTER_GUIDED`
transition: current procedure does not use ground-side `DO_SET_MODE` for the
passive handoff.
