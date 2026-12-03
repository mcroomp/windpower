# Load-cell firmware agent guide

## Purpose and scope

This directory is an independent PlatformIO project for the CSV-generating ESP32
load-cell sensor. It is not part of the root Python distribution or the LinkHub
Rust workspace. It extracts a two-HX711 sensor application without servo, pitch,
light-barrier, or InfluxDB code. Browser OTA is retained.
Do not reintroduce actuator control.

## Structure

- `platformio.ini`: pinned ESP32 Arduino platform, LOLIN D32 Pro board, HX711
  dependency, and serial-monitor settings. No automatic upload targets.
- `include/config.h`: GPIO assignments, timing/buffer limits, and build defaults.
- `include/hx711_input.h`: per-amplifier channel scheduler, input labels/gains,
  old-conversion discard, and configurable channel/gain settling (400 ms default).
- `include/runtime_config.h`: validated partial JSON configuration, limits, and
  canonical serialization (ArduinoJson).
- `include/time_status.h`: portable clock-status JSON serialization.
- `include/sample_csv.h`: plain sample record and ordered raw CSV serialization.
- `test/test_hx711.cpp`: native config, switching, settling, CSV, and time tests.
- `test/check_api.py`: opt-in live bench checks through production HTTP APIs;
  optionally verifies LinkHub CSV delivery and USB reboot/NVS persistence.
- `include/local_config.h.example`: template for the ignored local Wi-Fi/CSV
  configuration. Never put real credentials in tracked files.
- `launch_config.cmd.example`: template for ignored Windows launcher addresses.
  Keep local addresses, device identities, and personal paths out of tracked files.
- `src/main.cpp`: setup, HX711 acquisition task, bounded sample queue, CSV
  serialization/batching/HTTP retry, NTP timestamps, NVS configuration, and
  the HTTP configuration page.
- `include/ota.h`, `src/ota.cpp`: password-protected browser firmware upload on
  port 80. Empty local OTA password disables this service. Failed or aborted
  uploads must not reboot or return success.
- `README.md`: build, wiring, protocol, configuration, and runtime limitations.
- `backup_esp32.py`: independent uv inline-dependency utility for USB full-flash
  backup, size checking, and device verification. Explicit USB port required;
  its only permitted device commands are flash-id, read-flash, and verify-flash.
  Dumps/logs/manifests in ignored `backups/` may contain credentials; never upload
  them, commit them, or treat partial reads as verified backups.

## Execution and invariants

The sampling task on core 1 owns both HX711 objects. It timestamps each ADC
reading separately and passes plain-data records through a FreeRTOS queue.
Single-element overwrite queues expose the last reading per amplifier, complete
configuration requests, and active acquisition status independently of CSV/NTP.
Arduino `loop()` owns web requests, preferences writes, JSON/CSV strings,
filenames, and HTTP uploads. Do not share mutable strings between tasks.
Web handlers must not access the HX711 objects.

Keep the raw CSV columns in `sample_csv.h` and HTTP `filename` query parameter
in step with `linkhub/csv-map.json`. The receiver owns all calibration and
post-processing; do not convert counts to force on the ESP32.
Preserve per-sample input/gain tags and config revision across queued changes.
Each amplifier independently captures its configured channel list; disabling,
settling, or timing out on one must not suppress the other's readings.
CSV labels are stable A1/A2 and B1/B2 (primary/secondary on each board).
Keep the six-column raw schema and 300-row upload batches.
`GET/PATCH /api/config` validates updates as a whole and persists one `config`
JSON value under `rawes-loadcell` before publishing a configuration request.
No-op saves must not write flash or reset acquisition. `/api/status` separates
requested/adopted/applied revisions. `/api/csv/rotate` is an explicit POST,
not a save side effect. The setup helper uses this JSON API and preserves
unmentioned settings. See the README for the wire contract and channel/gain
constraints. Settling accepts the full uint32 millisecond range, including
zero, for experiments; retain the 400 ms default/recommendation, not a hard floor.

Do not silently substitute readings on timeouts, claim upload success for
non-2xx responses, weaken validation, or assume the inherited calibration fits
new hardware. Runtime limitations and bench checks are documented in the README.

## Validation

Run `pio run --project-dir loadcell` from the repository root for a firmware build.
If PlatformIO is missing, install using the Microsoft package feed command in
the README. Keep build artifacts in the ignored `.pio` directory.
Do not flash, erase NVS, or interact with physical hardware unless requested.
When changing CSV or hardware behavior, update the README and test that behavior
on the bench when authorized; a compiler check alone is not hardware validation.
