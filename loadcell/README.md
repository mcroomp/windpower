# ESP32 load-cell firmware

Standalone PlatformIO/Arduino firmware for a **LOLIN D32 Pro (ESP32)**.
Extracted from an existing sensor application without its custom library
dependencies, actuator code, or local configuration.

The two HX711 amplifiers, 100 ms default sample interval, 300-row upload batches,
and HTTP port 88 are retained. CSV carries raw ADC counts and acquisition
metadata; calibration and derived quantities belong to the receiver.
Browser-based OTA is retained. Servo motion, pitch/RPM/light-barrier sensing,
and InfluxDB are excluded.
There are no actuator outputs.

## Build

Install PlatformIO Core if it is not already available:

```powershell
uv tool install --default-index https://packagefeedproxy.microsoft.io/pypi/simple/ platformio==6.1.18
```

From this directory:

```powershell
Copy-Item include\local_config.h.example include\local_config.h
# Edit include\local_config.h with your Wi-Fi and receiving server.
pio run
```

The local header is ignored by Git. A build also works without it, but logs
missing Wi-Fi configuration and cannot upload. Original credentials are not copied.
Build output is `.pio\build\lolin_d32_pro\firmware.bin`.
PlatformIO downloads the pinned ESP32 platform, HX711, and ArduinoJson dependencies
on first build.

Uploading is a separate, explicit operation; do not connect actuators:

```powershell
pio run --target upload --upload-port COM_PORT
pio device monitor --port COM_PORT --baud 115200
```

Replace `COM_PORT` with the positively identified ESP32 serial port.
USB uploads use 115200 baud for reliability on the observed CH340 link.
Ordinary `pio run` never uploads or opens a monitor.
No filesystem image or external web assets are required.

## Private Wi-Fi and OTA configuration

Store both passwords in **`include/local_config.h`**, which is ignored by Git.
Create it by copying `include/local_config.h.example`, then edit the copy:

- `LOADCELL_WIFI_SSID`: your Wi-Fi network name.
- `LOADCELL_WIFI_PASSWORD`: your Wi-Fi password.
- `LOADCELL_OTA_PASSWORD`: a strong, unique browser-OTA password.
  An empty value disables OTA; the OTA username is `admin`.
- `LOADCELL_CSV_URL`: optional HTTP receiver URL; leave empty to configure it
  later through the sensor's web page.

Never put real values in `include/config.h`, the checked-in example,
`platformio.ini`, documentation, or compiler flags committed to Git.
Rebuild after editing the private header; these credentials are compiled into
the application, not provisioned through the CSV settings page.
Keep generated `.pio/` firmware and `backups/` private too: they can contain
the compiled credentials. Do not force-add ignored files.

## Back up the existing board over USB

Before replacing the old firmware, use the independent read-only utility.
Run these commands from the repository root:

```powershell
uv run --script loadcell\backup_esp32.py --help
uv run --script loadcell\backup_esp32.py --list
uv run --script loadcell\backup_esp32.py --port COM_PORT
```

Replace `COM_PORT` with the USB serial port you positively identified from the
listing (description, USB VID/PID, serial number/location). The utility never
guesses or connects during `--list`. Its inline dependency configuration uses
the Microsoft Python feed. It is independent of the installed PlatformIO version.

Close serial monitors first. Disconnect external mechanisms/actuators and put
the setup in a safe state: entering the bootloader interrupts the old firmware.
The utility resets the selected classic ESP32 into its serial bootloader,
detects the actual flash capacity, reads **all** flash, checks the exact byte
count, then runs esptool's full-image verification against the device.
It never issues flash-write, erase, or eFuse-write commands. It does upload
esptool's temporary helper to RAM, which is not a firmware installation.

Each attempt has a unique directory under Git-ignored `loadcell\backups`.
Only a completed and verified attempt gets `full_flash.bin` and `manifest.json`
with size, SHA-256, tool version, and USB identity. `esptool.log` records tool
output. Read progress is printed and logged at each 5% threshold, based on actual
bytes received, rather than every block. Unbuffered esptool output makes updates
visible during the read; verification is announced as a separate stage.
Failed attempts retain
`.partial.bin` if any bytes were read; do not
treat these as usable backups. The default baud is 115200 for reliability;
`--baud 460800` is available for known-good links.

Afterward, press EN/RESET or reconnect USB to resume the original firmware:
the utility intentionally leaves the device in the bootloader between operations
and after completion so the application cannot change NVS during verification.
If automatic bootloader entry fails, hold BOOT, tap EN, release BOOT, and retry.
Stop if security restrictions prevent reading; do not bypass protections.

The dump includes bootloader, partition table, applications, NVS, and filesystem
contents, **not source code or eFuses**. It may contain passwords: keep the entire
backup directory private, outside Git, and copy it to a safe second location.
An alternative `--output-dir` must also be kept out of version control.
This tool deliberately has no restore operation. Encryption, secure boot, or
changed eFuses can affect restorability; a verified read is not a tested restore.

## Wi-Fi firmware updates (OTA)

Set `LOADCELL_OTA_PASSWORD` in the ignored local configuration header before the
initial USB upload. With an empty password, OTA is disabled and reports this over
serial. Once connected, open `http://<device-ip>/` (port 80), sign in as `admin`
using your configured password, and upload
`.pio\build\lolin_d32_pro\firmware.bin` from a subsequent build.
The sensor validates the image using the ESP32 Update library and reboots only
after a completed update. Failed or aborted uploads report failure and do not
intentionally reboot. The page works without internet access or external scripts.
Configuration remains on port 88; `/serverIndex` also opens the OTA form.

Use the application `firmware.bin`, not a bootloader, filesystem, or merged image.
Keep the same board/partition layout for OTA builds. NVS configuration survives
normal application updates; pending samples do not. OTA is password-protected
on the server, unlike the original browser-only login. Transport is still plain
HTTP, so use only a trusted isolated network. This is not signed-image verification
or an automatic rollback system; keep USB recovery available.

## Wiring and calibration

| Amplifier / CSV input labels | HX711 DOUT | HX711 SCK |
|---|---:|---:|
| A (formerly lift) / `A1`, `A2` | GPIO 33 | GPIO 25 |
| B (formerly drag) / `B1`, `B2` | GPIO 34 | GPIO 32 |

Use the ESP32's 3.3 V logic levels and a common ground. Verify your HX711 board's
supply and logic requirements before wiring. GPIO 34 is input-only.
Pins, transport timeouts, and UTC offset live in
[include/config.h](include/config.h); the board is selected in
[platformio.ini](platformio.ini). Each amplifier has two multiplexed inputs.
No calibration, automatic tare, voltage
conversion, or force conversion is performed on the ESP32.
The receiver must apply calibration for the specific amplifier, input, and gain.
**Verify units, sign, zero, and scale against known loads before relying on
readings.** Gain alone does not determine load-cell sensitivity or zero offset.

## Configuration and CSV

The serial monitor prints the acquired IP. Open `http://<device-ip>:88/` to edit
the configuration JSON and inspect status, capabilities, and the clock.
Settings persist together as one JSON value in NVS (`config` under
`rawes-loadcell`); Wi-Fi and OTA credentials remain in the local build header.
The portable config model and validation live in
[include/runtime_config.h](include/runtime_config.h); channel scheduling and its
defaults live in [include/hx711_input.h](include/hx711_input.h).

The existing configuration helper
[configure_esp_csv.ps1](../scripts/configure_esp_csv.ps1) can set the destination.
It selects and verifies all four requested inputs using one partial update,
preserving sample interval, settling delays, NTP server, and the current filename.
Unchanged fields are not sent; unchanged configuration causes no flash write.
Application is asynchronous; use status to confirm acquisition has applied it.
For the Windows launcher, copy `launch_config.cmd.example` to the ignored
`launch_config.cmd` and configure the device URL and MAVLink connection locally.
Alternatively set `LOADCELL_DEVICE_URL` and `LINKHUB_CONNECTION` in the launching
environment. Never commit the local headers, launch configuration, firmware
binaries, flash backups, logs, or device-specific identifiers.

### HTTP API (port 88)

| Route | Purpose |
|---|---|
| `GET /api/config` | Complete saved/requested configuration |
| `PATCH /api/config` | Validate and persist a partial configuration update |
| `GET /api/status` | Active acquisition settings, application revisions, per-amplifier readings/health, Wi-Fi and CSV diagnostics |
| `GET /api/capabilities` | Firmware version, board, parameter bounds, allowed channels/gains, and settling recommendation |
| `POST /api/csv/rotate` | Flush the current batch and explicitly start a new file |
| `GET /time` | Current clock snapshot and actual NTP synchronization history |

Example PATCH body enabling all four inputs:

```json
{
  "sample_interval_ms": 100,
  "amplifiers": {
    "A": {
      "inputs": [{"channel": "A", "gain": 64}, {"channel": "B", "gain": 32}],
      "settle_ms": 400
    },
    "B": {
      "inputs": [{"channel": "A", "gain": 64}, {"channel": "B", "gain": 32}],
      "settle_ms": 400
    }
  },
  "csv": {"destination": "http://receiver.example:8999/v1/csv"},
  "time": {"ntp_server": "pool.ntp.org"}
}
```

Send `Content-Type: application/json`. Objects merge recursively, omitted fields
remain unchanged, and an `inputs` array replaces that amplifier's entire list.
Unknown keys, nulls, invalid types, and duplicate channels are rejected.

- `sample_interval_ms`: integer **10..60000**, default **100**; milliseconds
  between attempts, not Hz. Conversion readiness, timeouts, and settling limit
  actual throughput.
- `amplifiers.A` and `.B` identify physical HX711 boards. Within each, channel
  `A` is the primary input (gain **64 or 128**) and channel `B` the secondary
  input (gain **32 only**). CSV labels are always `A1/A2` and `B1/B2`
  respectively, regardless of which inputs are enabled.
- `inputs`: zero to two distinct channels in acquisition order. `[]` disables
  that amplifier; both amplifiers may be disabled. The default enables only
  channel A at gain 128 on each.
- `settle_ms`: integer **0..4294967295**, default **400**, independently per
  amplifier. There is no policy minimum or 60000 ms cap: callers may experiment.
  **400 ms is the datasheet settling recommendation at 10 SPS; shorter delays
  may return unsettled ADC values.** The firmware does not detect or change
  the hardware RATE pin. Zero removes only the extra settling wait, not
  conversion readiness or the old-conversion discard. The uint32 bound is
  for numeric safety, not a recommended operating range: negative values,
  fractions, and larger numbers are rejected before conversion. Settling
  never acts as a divisor; elapsed time accumulates in uint64 across `millis()`
  wraparound. Empty input lists bypass acquisition and its modulo operation.
- `csv.destination`: empty to pause upload/batching, or a plain HTTP URL with a
  hostname/IPv4 host, optional port 1..65535, and at most 512 characters.
  Changing it flushes any serialized batch to the old
  receiver first; failure returns 503 with settings unchanged. Queued, not-yet-
  serialized readings follow the new destination. A change does not rotate
  the file; its name and row sequence continue, and the new receiver gets a
  header. To change destinations with pending data, keep the old receiver
  available until the update succeeds.
- `time.ntp_server`: a hostname or IPv4 address, at most 253 characters;
  changing it restarts SNTP. Defaults to `pool.ntp.org`.

The entire candidate is validated before any flush or flash write. One NVS
value persists all settings before publishing them to acquisition. Success
returns `{"changed":true,"revision":...}` with **202** for acquisition changes
or **200** for transport/time-only changes. An unchanged update returns 200
with `changed:false`, no NVS write, and no acquisition reset. Invalid JSON or
settings return **400**, wrong content type **415**, oversized bodies (>2048
bytes) **413**, and persistence/allocation failures **500**, with a JSON `error`.
Revision counters are scoped to this boot.

On configuration changes, each affected amplifier discards the old conversion
and starts settling with its new settings. Each amplifier runs independently:
settling or timeout on one does not suppress valid readings from the other.
Configured inputs alternate only after a successful read. Settling applies on
every channel/gain change, so four-input throughput at the defaults is typically
about one reading/second/input. Inputs are never simultaneous.

#### HX711 timing reference

The [AVIA HX711 datasheet](https://cdn.sparkfun.com/assets/0/2/7/d/1/HX711_datasheet.pdf)
(electrical characteristics, settling-time footnote, and serial interface) specifies:

| RATE pin | Output data rate | Output settling time after power-up/reset/channel or gain change |
|---|---:|---:|
| Low | 10 samples/s | 400 ms |
| High (DVDD) | 80 samples/s | 50 ms |

These are datasheet operating figures, not a programmable delay range.
`settle_ms` is an ESP32-side wait; no settling-time value is sent to the HX711.
Its hardware conversion clock and DOUT-ready signal remain in control of data
availability. A ready word need not be fully settled after a switch, so accepting
an experimental shorter delay does not certify its measurement quality.
Remaining on one channel avoids repeatedly incurring channel-change settling.

The interface selects channel/gain using 25, 26, or 27 total clock pulses
(including the 24 data bits): A/128, B/32, or A/64 respectively. Other pulse
counts are not valid selections. RATE is hardware-selected, not changed by
these serial commands. At 80 samples/s the nominal conversion period is
12.5 ms, not an arbitrary software-requested rate.

`GET /api/status` distinguishes `requested_revision` (saved settings),
`active_revision` (adopted by the acquisition task), and `applied_revision`
(every enabled amplifier has produced its first reading under that revision;
disabled amplifiers count as applied). `config_pending` remains true until
the requested revision is applied; it does not become true on ordinary later
channel alternations or timeouts. `active_acquisition` reports the adopted
sample interval and amplifier settings.

Each amplifier reports `state` (`ready`, `settling`, `timeout`, `disabled`),
selected channel/gain when known, and `last_sample` (null before its first valid
reading). A retained sample includes its own `config_revision`, `age_ms`,
`clock_valid` (plausible date, not proof of SNTP), `input`, `channel`, signed
`raw`, and `gain`; it cannot be relabeled by later changes. Wi-Fi connectivity,
CSV filename, buffered rows, queue depth/capacity, dropped readings, failed
uploads, last upload error, and HX711 timeout counts expose delivery problems.
Raw status works without a CSV receiver or NTP.

`POST /api/csv/rotate` flushes a partial batch before changing the filename.
It returns 409 without a destination, or 503 while waiting for a valid clock
or when flushing fails. Failed rotation leaves the filename unchanged.

### Clock and CSV timestamps

- `GET /time` returns a non-cacheable clock snapshot:
  `unix_time_us` (UTC Unix microseconds), `uptime_us` (64-bit monotonic
  microseconds since boot), `ntp_synchronized`, and `last_sync_age_ms`.
  Synchronization is tracked from actual SNTP completion callbacks since boot,
  not from a plausible date. Before the first callback, `ntp_synchronized`
  is false and both `unix_time_us` and `last_sync_age_ms` are null.
  Afterward the flag remains true even if Wi-Fi disconnects; use the age to
  judge freshness. Age uses monotonic time, so wall-clock corrections do not
  change it. This is separate from the sample status's `clock_valid` flag.
  To estimate ESP-minus-host offset, compare `unix_time_us` to the midpoint
  of host UTC timestamps immediately before and after each request. Repeat
  and prefer the lowest-round-trip samples; report half the round-trip time
  as approximate network uncertainty, not a guarantee of UTC accuracy.
- CSV is posted as `text/csv` with `?filename=<timestamp>_tpdata.csv` (or an
  additional query parameter if the destination already has a query).
  For LinkHub, use `http://<host>:8999/v1/csv` or the port of your instance.

The ordered header is:

```csv
_rownum,_time,_time_unix_us,input,raw,gain
```

Each row contains **one input reading**, not one column per input. Arbitrary
enabled-channel combinations use the same schema and receiver mapping:

```csv
1,12:00:00.100,1795604400100000,A1,-1234,64
2,12:00:00.100,1795604400100000,B1,5678,64
3,12:00:00.700,1795604400700000,A2,-2345,32
4,12:00:00.700,1795604400700000,B2,6789,32
```

`raw` is a signed 24-bit ADC count, not a force or voltage. Each queued sample
retains its own label and gain; configuration updates cannot relabel older rows.

Row numbers start at one per file. Each reading is timestamped immediately
after its own ADC read, not after reading the other amplifier or uploading.
CSV rows require a plausible system date; `/time` exposes actual SNTP
synchronization and its freshness.
`_time_unix_us` is the UTC Unix timestamp in integer microseconds, including the
date. `_time` remains `HH:MM:SS.mmm` with the original fixed UTC+1 offset
(no daylight saving adjustment) for LinkHub's existing timing interface.
Filenames include milliseconds to reduce rotation collisions.

The supplied [LinkHub mapping](../linkhub/csv-map.json) matches this raw schema.
The mapping is loaded at LinkHub startup; channel configuration changes do not
require receiver changes. All post-processing,
including calibration and physical-unit conversion, is the receiver's job.

## Focused software tests

Native tests use the same pinned ArduinoJson headers as the firmware, with fake
ADCs. They exercise strict/transactional config validation and serialization,
partial updates, independent channel lists, disabled amplifiers, alternating
gains, reconfiguration while settling, discarded old conversions, zero and
long settling delays across timer wraparound, timeouts without phase advancement,
raw CSV metadata, and time-status JSON.
From the repository root on this Windows workstation, install the declared
firmware dependencies with `pio pkg install --project-dir loadcell`, then:

```powershell
New-Item -ItemType Directory -Force tmp\loadcell-tests | Out-Null
bash -lc 'g++ -std=c++11 -Wall -Wextra -Werror -Iloadcell/include -Iloadcell/.pio/libdeps/lolin_d32_pro/ArduinoJson/src loadcell/test/test_hx711.cpp -o tmp/loadcell-tests/test_hx711 && tmp/loadcell-tests/test_hx711'
uv run python -m pytest tests\unit\test_windows_setup.py -k esp
```

These are software tests with a fake ADC, not a full ESP32 simulation or a
physical calibration test. Also run the PlatformIO firmware build.

### Live bench verification

When hardware interaction is authorized,
[check_api.py](test/check_api.py) exercises the real
API, rejected/no-op updates, disabled inputs, zero/full-range settling values,
four-input alternation, independent amplifiers, and relative clock offset.
It temporarily changes settings and restores the starting configuration in
cleanup. The default check does not reboot or flash firmware.

Optional delivery/reboot checks require an already-running LinkHub receiver on
this host with [the supplied mapping](../linkhub/csv-map.json), bound to the LAN
and allowed through its firewall. If the sensor already has pending CSV data,
its original receiver must also remain reachable for destination changes.
Use only a positively identified ESP32 serial port; the reboot flag interrupts
acquisition. Example from the repository root:

```powershell
uv run python loadcell\test\check_api.py http://sensor-host.example:88 `
  --csv-port 8999 --serial-port COM_PORT `
  --log-dir simulation\logs\loadcell_live_check
```

These options check actual CSV posts through LinkHub, rotation, clean USB
reboot, and full NVS configuration persistence. LinkHub's journal holds the
received rows; `--log-dir` adds the boot log, delivery snapshot, and clock
comparison. Temporary zero-delay readings are functional tests, not evidence
of settled ADC accuracy or physical calibration.

## Reliability and limits

Acquisition runs independently of HTTP in a FreeRTOS task; plain-data samples,
configuration requests, and status snapshots cross bounded queues. No mutable
strings are shared between cores. A configuration request wakes the sampling
wait even when the previous interval was long.
Missing HX711 conversions and unsynchronized time are reported and do not
produce fabricated rows. HTTP failures, including non-2xx responses, retain the
current batch for retry every five seconds. The 600-reading queue drops new
samples with a counter and rate-limited serial warning when full. This is not durable storage:
power loss discards pending data, and an ambiguous HTTP failure can cause a
duplicate batch on retry. Only full batches are normally sent; file rotation
also flushes a partial batch.

Wi-Fi, the configuration page, and CSV transport are intended for a **trusted
isolated LAN**. The page has no authentication and HTTP is unencrypted.
There is no access-point provisioning mode, TLS, or on-device CSV storage.
Build success does not validate physical wiring, load calibration, Wi-Fi,
NTP, or end-to-end reception; these require a separate bench test.
