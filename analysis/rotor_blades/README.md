# Recorded rotor-blade analysis

Standalone Python project for the November/December side-view rotor study:
image-confirmed blade positions, motor-RPM synchronization, per-blade response
curves, settled collective comparisons and image-robustness audits.

This directory owns its package (`rotor_blades`), dependencies, environment,
lockfile and tests. It is **not part of the `rawes` distribution**. RAWES imports
are permitted if needed; the present tools only use their own modules, NumPy,
OpenCV and the standard library. No RAWES installation is currently required.
The inventory also requires `ffprobe` on PATH. The tools do not connect to
hardware or query a live LinkHub journal.

## Setup

From the repository root, install the standalone environment:

```powershell
uv sync --project analysis\rotor_blades --locked --dev
```

Commands below use `--project` to select this environment while keeping the
repository root as the working directory for data paths. Do not install the
tool's dependencies into the RAWES environment or supply temporary `--with`
packages to make validation pass.

Input recordings and concrete saved telemetry exports live in local
`experiments/` folders; output CSV, JSON, feature caches, evidence images and
graphs go below local `videoanalysis/`. Neither recordings nor generated
results are bundled fixtures. Inspect the captured scripts, parameters and
other saved artifacts rather than assuming today's RAWES defaults apply.

## Original recording: RPM to per-blade response

```powershell
$experiment = 'experiments\20261125T162618Z_smoothing-running_51b04718'
$video = "$experiment\video-a7e7c4b7-b0b9.webm"
$output = 'videoanalysis\results\20261125T162618Z_smoothing-running_51b04718_sideview'
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.analyze_rotor_blade_video $video $output
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.analyze_rotor_coverage $video "$output\events.json"
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.blade_speed_dispersion "$output\events.json"
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.video_rpm_alignment "$experiment\mavlog.json" $output --measured-ratio 10.88
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.rotor_phase_tracking $video $output
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.rotor_measurement_validation $video $output --camera november-side
```

Run in order. The original baseline/evidence commands require this specific
1920x1080 recording, including known validation phases; they are not an
arbitrary-camera tracker.

Key results:

- `phase_guided\blade_positions_vs_rpm.png`: identified per-blade observations.
- `phase_guided\blade_rpm_curves.png`: overlapping least-squares quadratic fits
  to individual observations over each blade's measured RPM range.
- `phase_guided\curve_fits.csv`: coefficients, counts and residuals.
- `phase_guided\blade_positions.csv`: primary-row positions, local RPM,
  optional root-relative offsets and exclusions.
- `phase_guided\comparison.json`: baseline versus guided coverage.
- `phase_guided\proposals.csv`: accepted and rejected phase proposals.
- `threshold_sensitivity.csv`: re-decoded three-threshold robustness audit.

`blade_rpm_response` can also plot a baseline analysis directory directly.
The phase tracker produces the improved plots automatically.

## December side-view experiments and collective response

Inventory the six sibling experiments, then corroborate collective semantics
against captured scripts, parameters and actual servo-output commands:

```powershell
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.experiment_inventory
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.experiment_inventory --semantics-only
```

For each recording with sufficient observed rotation and saved telemetry:

```powershell
$name = '20261202T111229Z_step-collective_c1843e3e'
$video = "experiments\$name\video-fd149bea-d195.webm"
$output = "videoanalysis\results\${name}_sideview"
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.rotor_experiment_maps $name
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.rotor_measurement_validation $video $output --camera december-side
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.blade_collective_response $name
```

The mapper fits the unknown video receipt-time offset and invokes the phase
tracker. Insufficient rotations or bad alignment fail explicitly.
Camera geometry, experiment names, camera identifiers, the supplied 10.88
motor/rotor ratio and captured H3 mixer assumptions are study-specific:
inspect them before applying this workflow to another setup.

Collective exports include a timeline, per-RPM-band response plots,
`collective_response.json` and `collective_measurements.csv` with all
associations/exclusions. Actual electrical collective is reconstructed from
recorded servo outputs; latched `OL_COL` alone is not proof of applied output.

## Quality gates and limits

- Actual video presentation timestamps are used, not nominal frame rates.
- Integrated motor RPM supplies local phase progression between independently
  observed blue passages. Inconsistent turns and missing telemetry are flagged,
  not extrapolated. Predictions alone never become measurements.
- Marker support, residual, temporal-bracketing and unique-section gates remain
  in place. The guided union preserves baseline measured rows.
- Primary position is image x at row y=260 at the uppermost cyan-marker phase,
  not nearest-camera blade-tip position, calibrated length or mechanical pitch.
- Auxiliary y=160/y=360 outputs can select background features and are not
  equally validated primary data. Quantitative front-view tracking is excluded.
- Yellow labels mean passage order relative to red/blue, not independently
  established physical black-tip identities.
- RPM fits combine acceleration/deceleration and are descriptive, not physical
  laws. Collective-sweep RPM associations are confounded by collective and time.
- Collective comparisons require active hold, nearby actual outputs agreeing
  with commands, settled commands, sustained steady RPM and three surviving
  segmentation-threshold variants within two pixels. Visibility selection bias
  remains. Rejected measurements are exported.
- Root-relative x removes root translation, not full perspective or rigid-body
  motion. Camera, rig and yaw movement remain confounders. Threshold spread is
  robustness, not accuracy; bin interquartile spread is not a confidence interval.

## Complete-study gallery

```powershell
uv run --project analysis\rotor_blades --no-sync python -m rotor_blades.rotor_study_report
```

This fixed-study renderer expects all four mapped recordings, inventories,
contact sheets, threshold audits, collective results and locally produced
`eligibility.json` exports for nonrotating recordings. Those eligibility
exports came from the full-decode investigation, not the rotating-video mapper.
The renderer fails on missing inputs; it is not required for individual maps.
Use any processing module's `--help` for its arguments.

## Independent validation

Run inside this directory, independently of the repository's simulation tests:

```powershell
uv sync --locked --dev
uv run --no-sync ruff check .
uv run --no-sync pyright
uv run --no-sync python -m pytest -q
```

Tests live in `tests/` and use this project's pytest configuration, not RAWES
test fixtures. The dedicated `rotor-blades.yml` workflow runs these same checks.
The main project's packaging/lint configuration excludes this standalone
directory; it does not install OpenCV or collect these tests.
