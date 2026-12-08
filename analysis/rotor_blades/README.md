# Recorded rotor-blade analysis

Offline OpenCV tools for the November/December side-view rotor study. They
measure per-blade image positions, align saved motor RPM to video, recover
image-confirmed passages, and plot RPM and settled-collective responses.
They never connect to hardware or query a live LinkHub journal.

## Setup and inputs

Run from the repository root. Install this toolchain's declared dependencies with
`uv sync --dev --extra rotor-analysis`. Add `--extra simulation` if you also need
the rest of the scientific stack. The `rotor-analysis` extra owns NumPy and
headless OpenCV; these are not undeclared transient dependencies.
After syncing, commands can use `uv run --no-sync python`. The explicit
`--with opencv-python-headless` in the historical commands below is redundant
when the extra is installed.
The inventory additionally requires `ffprobe` on PATH.

Source recordings and MAVLink exports stay in local `experiments/` folders;
generated CSV, JSON, feature caches, evidence images and graphs stay in
`videoanalysis/`. Neither recordings nor generated results are bundled fixtures.
Inspect all saved artifacts first, including the captured Lua scripts and
parameter snapshots: current working-tree defaults need not match a recording.

These are study-specific tools, not an arbitrary-video tracker:

- The original camera is calibrated by image regions for the November
  1920x1080 side view; the December camera has a separate geometry.
- The measured motor-to-visible-rotor ratio supplied for this study is 10.88.
- December batch names, camera identifiers and collective mixer reconstruction
  are tied to the captured experiments. Inspect/update those assumptions before
  applying this workflow to a different setup.
- Quantitative front-view tracking is deliberately excluded.

## Original recording: RPM to per-blade response

In PowerShell, set the original video and a local result directory:

```powershell
$experiment = 'experiments\20261125T162618Z_smoothing-running_51b04718'
$video = "$experiment\video-a7e7c4b7-b0b9.webm"
$output = 'videoanalysis\results\20261125T162618Z_smoothing-running_51b04718_sideview'
```

Run these commands in order:

```powershell
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.analyze_rotor_blade_video $video $output
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.analyze_rotor_coverage $video "$output\events.json"
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.blade_speed_dispersion "$output\events.json"
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.video_rpm_alignment "$experiment\mavlog.json" $output --measured-ratio 10.88
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_phase_tracking $video $output
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_measurement_validation $video $output --camera november-side
```

The original baseline/evidence commands intentionally require the original
recording, including its known validation phases. Do not use them on a new
camera and interpret their output as calibrated measurements.

Key results:

- `phase_guided\blade_positions_vs_rpm.png`: identified per-blade observations.
- `phase_guided\blade_rpm_curves.png`: overlapping least-squares quadratic
  curves, fitted to individual observations over each blade's measured range.
- `phase_guided\curve_fits.csv`: coefficients, sample counts and fit residuals.
- `phase_guided\blade_positions.csv`: primary-row positions, local RPM and
  optional root-relative offsets, including rejection reasons.
- `phase_guided\comparison.json`: baseline versus guided coverage.
- `phase_guided\proposals.csv`: accepted and rejected phase proposals.
- `threshold_sensitivity.csv`: re-decoded three-threshold robustness audit.

`blade_rpm_response` can also plot a baseline analysis directory directly.
The phase tracker produces the improved plots automatically.

## December side-view experiments and collective response

Inventory the six sibling experiments, then corroborate collective semantics
against captured scripts, parameters and actual servo-output commands:

```powershell
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.experiment_inventory
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.experiment_inventory --semantics-only
```

For each recording with sufficient observed rotation and saved telemetry:

```powershell
$name = '20261202T111229Z_step-collective_c1843e3e'
$video = "experiments\$name\video-fd149bea-d195.webm"
$output = "videoanalysis\results\${name}_sideview"
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_experiment_maps $name
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_measurement_validation $video $output --camera december-side
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.blade_collective_response $name
```

The batch mapper uses inventory telemetry, fits the unknown video receipt-time
offset, and invokes the phase tracker. Insufficient complete rotations or bad
alignment fail explicitly. Run `--help` on any module for its arguments.

Collective outputs include a timeline, per-RPM-band response plots,
`collective_response.json`, and `collective_measurements.csv` containing all
associations and exclusions. Actual electrical collective is reconstructed
from the recorded H3 servo outputs; latched `OL_COL` alone is not proof of
currently applied output.

## Quality gates and interpretation

- Use actual video presentation timestamps, not nominal container frame rates.
- Integrated motor RPM supplies local phase progression between independently
  observed blue passages. Inconsistent turns and missing telemetry are flagged,
  not extrapolated. Predictions alone never become position measurements.
- Marker support, residual, temporal-bracketing and unique-section gates remain
  in place. The guided union preserves baseline measured rows.
- The primary quantitative position is image x at row y=260, at the uppermost
  cyan-root-marker phase. It is not a nearest-camera blade-tip measurement,
  fixed physical radius, calibrated length or mechanical pitch angle.
- Auxiliary y=160/y=360 outputs remain available for audit but can select
  background features; do not treat them as equally validated primary data.
- Yellow labels mean passage order relative to red/blue, not independently
  established physical black-tip identities.
- RPM response curves are descriptive, combining acceleration/deceleration.
  Camera, rig and yaw movement remain; collective-sweep RPM fits are confounded
  by changing collective and time.
- Collective comparisons require active hold, nearby actual outputs agreeing
  with the command, settled commands, sustained steady RPM and three surviving
  segmentation-threshold variants within two pixels. These gates reject many
  samples and can introduce visibility bias. Raw rejections remain exported.
- Root-relative x removes observed root translation, not full perspective or
  rigid-body motion. Threshold sensitivity is robustness, not ground-truth
  accuracy; bin interquartile spread is not a confidence interval.

## Complete-study gallery

`uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_study_report`
builds the original study's local HTML gallery. This is a fixed-study renderer,
not the required entry point for individual recordings. It expects all four
mapped recordings, inventory/contact sheets, threshold audits, collective
results and locally produced `eligibility.json` exports for nonrotating videos.
Those eligibility exports came from the full-decode investigation, not from
the rotating-video batch mapper; the report fails if expected inputs are absent.

## Focused validation

CI installs both `simulation` and `rotor-analysis` extras before its
repository-wide lint and unit/simtest jobs. To reproduce its lint gate locally,
run `uv sync --locked --dev --extra simulation --extra rotor-analysis`, followed
by `uv run --no-sync python -m pytest tests/lint --run-lint -m lint -v`.
Do not validate missing dependencies only through `uv run --with`: its temporary
environment can hide imports missing from the declared CI environment.

```powershell
uv run --no-sync ruff check analysis\rotor_blades tests\unit\test_blade_collective_response.py tests\unit\test_blade_rpm_response.py tests\unit\test_blade_speed_dispersion.py tests\unit\test_rotor_phase_tracking.py tests\unit\test_video_rpm_alignment.py
uv run --no-sync --with opencv-python-headless pyright analysis\rotor_blades tests\unit\test_blade_collective_response.py tests\unit\test_blade_rpm_response.py tests\unit\test_blade_speed_dispersion.py tests\unit\test_rotor_phase_tracking.py tests\unit\test_video_rpm_alignment.py
uv run --no-sync --with opencv-python-headless python -m pytest tests\unit\test_blade_collective_response.py tests\unit\test_blade_rpm_response.py tests\unit\test_blade_speed_dispersion.py tests\unit\test_rotor_phase_tracking.py tests\unit\test_video_rpm_alignment.py -q
```
