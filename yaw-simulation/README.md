# Offline yaw simulation workspace

This directory owns the uncommitted yaw analyses, motor hypotheses, PID/notch
sweeps, diagnostic scripts and focused tests. It reuses the repository's committed
`analysis`, `arduloop`, `groundstation` and `simulation` packages; it does not fork
the flight stack or change production parameter loading.

Run commands from the repository root with `uv run --directory yaw-simulation`.
Python's working directory supplies the local `yaw_simulation` package, while
the parent project's existing environment supplies the shared packages and
scientific dependencies. No separate installation or import-path patches are
required.

## Structure

| Path | Purpose |
|---|---|
| `yaw_simulation/classify_yaw_experiments.py` | Compare capture quality, yaw smoothness and attitude mismatch across saved experiments. |
| `yaw_simulation/reproduce_yaw_motor.py` | Fit a delayed motor response and run an autonomous scalar heading/PID/Lua-observer loop. |
| `yaw_simulation/reproduce_yaw_ringdown.py` | Calibrate local powered-motor hypotheses against the non-clipping ring-down. |
| `yaw_simulation/sweep_yaw_pid.py` | Hold the plant fixed while testing PID/low-pass or error-notch settings. |
| `yaw_simulation/notch_params.py` | Resolve AP target/error notch-bank settings into the shared arduloop parameter object. |
| `yaw_simulation/tests/oneoff/` | Detailed DataFlash/PID, clipping and pulse-response diagnostics. |
| `tests/` | Focused unit and model-behavior tests. |
| `pyrightconfig.json` | Local analysis roots, inheriting repository type-check settings. |

Captures remain in the canonical
[`simulation/logs`](../simulation/logs/) tree. Existing reports and NPZ inputs
remain under [`tmp`](../tmp/), preserving their browser/artifact paths. No
hardware notes or captured measurements are moved.

## Commands

Classify saved experiments, writing to `tmp/yaw-experiment-classification`:

```powershell
uv run --directory yaw-simulation python -m yaw_simulation.classify_yaw_experiments
```

Fit a motor or ring-down using the corresponding module's documented NPZ schema:

```powershell
uv run --directory yaw-simulation python -m yaw_simulation.reproduce_yaw_motor --traces <vehicle-clock.npz> --experiment <capture-dir> --output ..\tmp\yaw-motor-reproduction
uv run --directory yaw-simulation python -m yaw_simulation.reproduce_yaw_ringdown --traces <nonclipped-pid.npz> --experiment <capture-dir> --output ..\tmp\yaw-ringdown-reproduction
```

Paths supplied to these commands are relative to this workspace, not the
repository root. For the existing ring-down model and capture:

```powershell
$capture = '..\simulation\logs\linkhub\experiments\20261125T121836Z_fixed-lease-time_327e98ca'
uv run --directory yaw-simulation python -m yaw_simulation.sweep_yaw_pid --model-result ..\tmp\yaw-ringdown-reproduction\result.json --experiment $capture --output ..\tmp\yaw-pid-sweep
uv run --directory yaw-simulation python -m yaw_simulation.sweep_yaw_pid --sweep notch --model-result ..\tmp\yaw-ringdown-reproduction\result.json --experiment $capture --output ..\tmp\yaw-notch-sweep
```

Run one-off diagnostics as modules, for example:

```powershell
uv run --directory yaw-simulation python -m yaw_simulation.tests.oneoff.inspect_nonclipped_yaw_pid
```

These inspect existing exports and DataFlash files. For problematic hardware
captures, query LinkHub's canonical journal first; see
[the transport owner](../design/linkhub.md).

## Interpretation

The models are empirical mechanisms, not identified hardware twins. Motor fits
must be checked against held-out command/RPM data. Selecting a model against a
previously held-out envelope makes that data model-selection evidence, not fresh
validation. Orientation associations do not isolate causality.

Sweeps report sustained raw-rate settling, heading-offset recovery, explicit
synthetic gyro-noise stress, and sensitivity to other saved motors. Clipping or
leaving the fitted command range invalidates late physical-amplitude predictions.
The notch sweep retains captured PID gains and low-pass settings, with P-only
comparison controls; it cannot pass by moving oscillation outside the original
frequency band.

`notch_params.rate_axis_params` resolves `ATC_RAT_*_NTF/NEF` into
`FILTn_TYPE=1`, `FILTn_NOTCH_FREQ`, `FILTn_NOTCH_Q`, and `FILTn_NOTCH_ATT`.
Bank Q means frequency divided by bandwidth, as in Copter 4.7.1's
`AP_NotchFilter_params::setup_notch_filter`; it is not the biquad's internal Q.
Selected missing or invalid bank definitions raise errors. The firmware does not
enforce the documented 10 Hz minimum in its parameter-write or notch-setup paths,
but accepting a value does not validate safe hardware tuning. Dynamic gyro
harmonic-notch tracking and frequency-slew limits are not modeled.

These tools do not connect to hardware, write vehicle parameters, or deploy Lua.

## Validation

```powershell
uv run --directory yaw-simulation python -m pytest tests
uv run --directory yaw-simulation ruff check yaw_simulation tests
uv run --directory yaw-simulation python -m pyright
```
