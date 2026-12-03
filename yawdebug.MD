# Yaw / trim investigation diary

## 2026-11-25: separating observed trim and PID variation

Follow-up question: is the fast oscillation in the Lua trim, the yaw PID,
or both? In the latest experiment's 140-146 s high-collective rough window:

| Recorded signal | Sample std, normalized units | Sample std, percentage points |
|---|---:|---:|
| Lua `YFF_T` trim | 0.00425 | 0.425 |
| PID P term | 0.03643 | 3.643 |
| PID I term | 0.000204 | 0.020 |
| Lua `YFF_U` output readback | 0.03699 | 3.699 |

This is a comparison of raw received samples, not equal-time-weighted
variances: trim is emitted much less frequently than PID telemetry and both
have delivery gaps. There were 69 diagnostic frames and 732 yaw PID frames.
The output readback and PID P have comparable variation, while the recorded
trim varies much less. In these received PID frames reported D and ordinary
FF are zero; `PID_TUNING` does not report derivative feedforward and is not
a complete actuator decomposition.

An exploratory 8.3 Hz sine fit with a separate offset and linear trend in
each 0.6 s fragment gives RMS fitted **peak amplitudes** of about 0.0032 for
trim, 0.0522 for P, and 0.0489 for the Lua output readback. Only two
fragments were available for each fit, the fragments need not be identical,
and their amplitudes must not be interpreted as a precise contribution
ratio. P timestamps use LinkHub's last-observed boot clock, not a native
PID timestamp. The diagnostic median source interval was 54 ms, making
8.3 Hz close to its sampling limit; aliasing, gaps and stale values are
possible. The values nevertheless support a small trim ripple accompanying
a much larger fast P/output oscillation, not a trim-only oscillation.

In the earlier `run-faster` 80-90 s window, a 7.6 Hz fit yields roughly
0.0065 trim, 0.0888 P and 0.0854 output-readback RMS fitted peak amplitude
over 15 fragments for each signal. Again the fragment sets need not align.
Its raw-sample stds are 0.00742 for trim and 0.07163 for P. This is
consistent with the latest rough example but shares the clock, sample-rate,
and freshness limitations above.

For comparison, in the latest low-collective 152-156 s smooth window,
trim std was 0.00356 while P std was 0.00678. Both cases show some trim
variation; raw std includes slow trim drift and is not by itself a measure
of the 8 Hz component. The trim can also influence the operating point or
stability without visibly being the largest rapidly varying signal. P
responds to measured yaw error whether the original disturbance is mechanical,
sensor-related, or a feedback instability. These observations therefore
identify **which recorded terms move**, not which term initiated the
oscillation. A matched fixed-trim versus adaptive-trim comparison, under
the current safe hardware procedures, is needed to test trim causality.

Reproduce the sample and fragment calculations with
`uv run python tmp/yaw_trim_pid_study.py`. No controller parameters were
changed and no hardware was operated.

## 2026-11-25: collective sweep explains an important comparison

The earlier same-speed comparison missed a major confounder: although the
separate Bluetooth rotor-drive command stayed at 53%, `RAWES_THR` was being
swept from high collective to low and back to high. The best examples of
rough and smooth behavior therefore differ in **collective**, not just in
trim or motor speed. Native `linkhub query nvf` shows the transmitted sweep,
and `statustext` confirms Lua received it and reported passive GUIDED hold.
The installed script version is still not verified. Current `rawes.lua`
passes `RAWES_THR` through the passive GUIDED thrust/collective path.

Examples from experiment `20261118T151819Z_anchored-now_220c1c2b`; times
below are seconds since the experiment started, based on host receive time:

| Condition | Interval | Transmitted collective | Reported motor RPM mean | Yaw-rate std | Output 9 std | Mean Lua trim |
|---|---:|---:|---:|---:|---:|---:|
| Rough | 140-146 s | 1.0 | 583 | 19.3 deg/s | 36.7 us | 13.47% |
| Smooth | 152-156 s | 0.0 | 579 | 3.1 deg/s | 7.6 us | 15.17% |
| Rough again | 164-166 s | 1.0 | 577 | 19.1 deg/s | 35.8 us | 13.03% |

These are not a controlled experiment: command timing uses transmission
timestamps, the host receives bursts, PID records lack their own timestamp,
and other conditions could have changed. The gyro's native boot clock has
about 3.83 s of samples separated by at most 0.1 s in the six-second rough
window and 2.78 s in the four-second smooth window; the last rough window
has only 0.75 s, so treat it as corroboration rather than strong evidence.
Mean swash outputs 1/2/3 are approximately 1582/1573/1722 us for the first
rough window and 1226/1225/1375 us for the smooth window. This supports
an actual swash change, although servo output is not measured blade pitch.

The earlier cross-session `run-2` smooth example was also at or near zero
collective, while `run-faster`'s rough 80-90 s example was at or descending
from full collective. Comparing those windows alone does not isolate rotor
speed as the cause. In the latest experiment, during the rising sweep the
two-second 160-162 s window averages 0.47 transmitted collective and has
2.5 deg/s yaw-rate std; 162-164 s averages 0.92 and has 19.5 deg/s std.
The measurements do not establish an exact threshold, causal latency, or
why this load/geometry change matters.

P-term std is 0.0364 in the first high-collective example versus 0.0068 at
low collective. Output 9 sampled between 1044 and 1196 us in the rough
window, versus 1128-1176 us in the smooth window. Thus the large P/output
variation is consistent with the rate controller responding to the yaw
signal; hitting a 1000 us floor is not necessary to explain *these sampled
intervals*. Unsampled extremes and the actual servo limits remain unknown.
The different mean trim values might be a cause, a consequence, or a load
change; no fixed-trim comparison establishes their causal role.

An exploratory 0.6 s device-clock spectrum in the 8.33 Hz bin gives rough
gyro power about 0.94/0.75/165.33 for roll/pitch/yaw and smooth power about
0.11/0.46/0.49 (units `(deg/s)^2/Hz`). That bin is predominantly yaw in
the selected rough fragments, rather than equal-axis motion. It uses only
two rough and three smooth fragments and interpolates inside gaps of up to
0.1 s; it cannot distinguish genuine yaw motion from axis-specific sensor
vibration and does not prove a control-loop instability.

The current leading possibilities are collective-dependent mechanical or
aerodynamic excitation, a collective-dependent plant/load that reduces
yaw-loop stability margin, or gyro vibration coupled into feedback. The
data do not select among them. In particular, rate-P feedback directly
correlates output with measured yaw even when an external disturbance
initiates the oscillation. The similar mean RPM does not imply similar
instantaneous RPM: its received std is 28.6 RPM in the first rough example
versus 10.9 RPM in the smooth one.

For examples, see the [collective and roughness timeline](simulation/logs/linkhub/experiments/20261118T151819Z_anchored-now_220c1c2b/yaw_smooth_vs_rough.png)
and [device-clock waveforms](simulation/logs/linkhub/experiments/20261118T151819Z_anchored-now_220c1c2b/yaw_smooth_vs_rough_waveforms.png).
The waveform plots break lines across gaps over 25 ms; their window labels
use receive time and the samples use the boot clock. The exploratory
reproduction scripts are `tmp/yaw_collective_study.py` and
`tmp/yaw_axis_study.py`. The video does not have a verified synchronization
marker, so experiment-second labels must not be presented as precise video
timestamps.

For a future safely planned investigation, first confirm settings and record
synchronized IMU, motor output/RPM, actual collective or blade pitch, and
independent body motion. Compare repeated high-low-high collective holds
at matched speed, then fixed/adaptive trim at matched collective and speed.
This separates collective dependence from trim adaptation; neither a new PID
gain nor a trim-algorithm change is established by these observations.
No hardware was connected or operated in this offline follow-up.

## 2026-11-24: scope and evidence

Goal: understand why counter-rotation is smooth in some experiments and
oscillates in others, whether Lua identifies a useful steady trim, what the
PID adds, and what needs to be recorded to distinguish the causes.

Work is offline. No hardware connection, parameter write, arm command, or
Lua deployment has been attempted. Preserve existing local modifications.
The saved experiments under `simulation/logs/linkhub/experiments/` are local
artifacts, not committed test fixtures. The latest six complete `mavlog.json`
exports are from 2026-11-18; two contain no armed vehicle interval. A seventh
experiment directory has no completed export. The current checked-in Lua is
the behavior traced below, but these recordings do not establish the exact
script version deployed at the time.

The local ArduPilot checkout matches the repository's pinned `Copter-4.7.1`
tag. This establishes which source was inspected, not the version actually
running on the recorded flight controller.

## Control-path trace

- [`scripts/rawes.lua`](scripts/rawes.lua) runs on a nominal 10 ms tick.
  When armed and the relevant mode is active, it reads Motor4 output PWM and
  body `gyro:z()`, calculates `target = clamp(u - gyro_z / YFF_A, 0, MAX)`,
  low-passes that target, and writes the result to `H_YAW_TRIM`.
- In passive mode this only happens after a successful GUIDED hold. A
  non-negative `ENTER_PASSIVE` seed pins trim; a negative seed selects the
  adaptive observer. The latest experiment's journal confirms param1 `-1`.
  Steady/takeoff and active manual mode use the adaptive path.
- Lua normalizes output PWM using `SERVO9_MIN/MAX`. The default observer
  slope is derived from 0.504 RPM/us, with a nominal 0.3 s filter. Those are
  source/default values, **not verified actual experiment parameters**.
- ArduPilot's heli yaw-rate PID computes P+I+D plus feedforward, constrains
  the controller output, adds `H_YAW_TRIM` in the heli mixer when its
  autorotation, rotor-output, and servo-mode gates permit, and maps the combined output through the DDFP
  thrust/actuator mapping. The heli source defaults are linear, but configured
  DDFP mapping and battery compensation were not captured in these exports.
  Thus a normalized PWM is not automatically equivalent to trim units under
  all configurations.
- Important coupling: with approximately linear unsaturated output,
  `u ~= trim + PID`, so the observer's update follows approximately
  `(PID - gyro_z / YFF_A) / tau`. It is not simply an independent slow
  feedforward measurement. The nominal 0.3 s setting and the PID I-term can
  interact; this is a hypothesis to test, not yet proof of an instability.
- `run_yaw_trim` passes a fixed 10 ms step into the filter, not measured
  elapsed time. If Lua ticks are delayed or skipped, the observer's
  time constant in wall time becomes longer than configured. The received
  diagnostics cannot establish the actual script tick cadence, so capture
  tick timing before changing this behavior.
- The diagnostic table in the Lua source persists values between emissions.
  A set mask indicates that a value has been set, not necessarily that it was
  updated on the current tick. If trim updates stop or the mode changes,
  previously published `YFF_T/U/GZ` can remain in emitted frames. Consumers
  must not infer freshness solely from the mask.

## Recorded data and first comparisons

[`analysis/analyze_motor_sessions.py`](analysis/analyze_motor_sessions.py)
was updated in the preceding work to support the experiment export format,
count/cursor validation, 10 s windows, motor command events, and explicit
unavailable results. Its report is `tmp/experiment-yaw-analysis.json`.
It uses host receive time and 100 ms bins, keeps only samples covered by
fresh vehicle heartbeats, and does not establish high-frequency smoothness.

Native `linkhub query` confirmed the latest complete experiment contains
`DEBUG_FLOAT_ARRAY`, `PID_TUNING`, `SERVO_OUTPUT_RAW`, `RPM`, and attitude
records. The Lua diagnostics carry `YFF_T`, `YFF_U`, and `YFF_GZ`. It sent
`ENTER_PASSIVE(-1)` at about 22.8 s, after the runup sequence.

Representative comparisons (times are seconds from experiment start):

| Experiment and window | Motor RPM mean | yaw-rate std | yaw target std | output 9 std | Lua trim mean |
|---|---:|---:|---:|---:|---:|
| `run-2`, 140-150 s | 499 | 2.3 deg/s | 1.0 deg/s | 5.7 us | 10.7% |
| `run-faster`, 80-90 s | 664 | 37.4 deg/s | 4.5 deg/s | 70.4 us | 11.4% |
| `anchored-now` (220c1c2b), 140-150 s | 582 | 18.0 deg/s | 2.6 deg/s | 35.0 us | 13.6% |
| same, 150-160 s | 582 | 3.1 deg/s | 1.5 deg/s | 7.2 us | 15.3% |
| same, 160-170 s | 582 | 19.0 deg/s | 2.6 deg/s | 37.2 us | 13.5% |

These are raw received samples in fixed host-time windows, not a controlled
comparison. Delivery gaps are substantial; the heartbeat-filtered analysis
has only about 3-4 s of adjacent-bin coverage in each of the last three
windows. Target, trim, load, and data coverage can differ. The similar
measured RPM and unchanged Bluetooth drive command do not isolate the cause:
collective was swept, as detailed in the 2026-11-25 entry above. In these
windows D and FF are zero in the telemetry,
I is small, and P changes with yaw-rate error. PID telemetry contains the
filtered PID state and is not an actuator output.

In `run-faster` at 80-90 s, observed P has std 0.0716 normalized units,
while `YFF_U` has std 0.0683 and `YFF_T` has std 0.0074. Thus the fast
output variation in this window is much larger than the variation of the
filtered trim readback and is consistent with the rate-P feedback path.
With a 0.3 s observer time constant, an ideal first-order filter attenuates
a 7.5 Hz target oscillation to about 7% of its input amplitude. The actual
configured tau and output mapping are unknown, and this comparison cannot
exclude trim from contributing to loop instability or lower-frequency drift.
In the latest experiment, average trim rises from about 13.6% in a rough
window to 15.3% in the intervening smooth window and returns to 13.5% in
the next rough window. Whether that shift is cause, consequence, or a load
change is unresolved; similar rotor speed does not imply identical torque.

I also fitted a simple first-order filtered-P response to the P and
`desired-achieved` fields in the same `PID_TUNING` messages. For the
`run-faster` 80-90 s window, using the journal's last-observed boot clock,
the first half fits an effective gain of 0.123 and cutoff around 15 Hz; on
the second half its one-step P error RMS is 0.0042 versus 0.0196 for simply
reusing the previous P. Receive-time fitting gives about 0.120 and 9 Hz
instead. The fit is useful evidence of filtering, not a readback of
`ATC_RAT_YAW_P` or `FLTE`: the message lacks its own source timestamp and
does not report dynamic P scaling, notch configuration or P-limit state.
Interpolated/missing controller updates and other filters can bias the fit.
The experimental script is `tmp/pid_ident_study.py`; do not use its fitted
numbers as hardware settings.

Device-clock spectral analysis in `run-faster` at 80-90 s finds
the strongest component around 7.6 Hz in both body yaw-rate telemetry and
output 9. Native timestamp gaps restrict the usable contiguous segment to
about 7.7 s. At 50 and 100 Hz interpolation, 2 s Welch segments locate the
peak at 7.5 Hz and give output relative to gyro phase near 142 degrees.
There are only about six overlapping segments and the clock is quantized;
the very high sample coherence is not a reliable confidence bound. On the
inspected AP source, both timestamps use boot time: gyro uses milliseconds
and servo uses 32-bit microseconds, which can wrap. The AP attitude gyro and
Lua's gyro use the same AHRS source. Neither
this peak nor output correlation establishes whether the excitation is
mechanical, sensor vibration, controller feedback, or a combination.

For the latest experiment, gaps prevent a long contiguous spectrum. Using
non-overlapping 0.6 s blocks that do not bridge gaps gives coarse 1.67 Hz
frequency bins. The 140-150 s rough window has its largest gyro component in
the 8.33 Hz bin (five usable blocks), while the 150-160 s smooth window has
about 280 times less gyro power in that same bin (six blocks). The 160-170 s
rough window again peaks in the 8.33 Hz bin, but only two blocks are usable.
These blocks are not necessarily statistically independent; sparse coverage,
coarse resolution, and feedback-driven correlation preclude a precise
frequency or causal inference.

As an additional exploratory check, a shared-frequency sinusoid with a
separate phase and linear baseline per contiguous 0.6 s fragment gives
roughly 8.3 Hz in `run-faster` at 50-60 s (mean motor RPM 554), 7.7 Hz at
80-90 s (mean RPM 664), and 8.4 Hz in the latest run at 140-150 s (mean
RPM 582). The first two provide evidence against a simple frequency
proportional to motor speed, but they are uncontrolled windows and the fit
assumes a common sinusoidal frequency within each window. Leave-one-block-out
fits were similar; that is a sensitivity check, not a statistical confidence
interval. Do not rule out a mechanical excitation or rotor harmonic.
The calculation is in `tmp/oscillation_freq_study.py`.

In that rough window, 6.6% of emitted Lua samples report `YFF_U=0`, and
5.8% of received PWM samples are exactly 1000 us. With the *unverified*
default observer slope, the unclipped target calculated from the reported
Lua values is negative for 9.4% of samples; clipping those samples would
increase its sample mean by approximately 0.00137 in normalized output.
That is a plausible bias mechanism, not proof of actual slope, active update
freshness, or its effect on stability. The smoother latest-session windows
did not show this floor behavior.

## Gear ratio investigation: independent video evidence

The user proposed 10.88:1 rather than the repository's assumed 10:1. The
latest complete experiment contains a usable portrait video showing all four
blades; the red blade-root marker provides an independent rotor clock.
Extracting the video at 20 Hz using its presentation timestamps and tracking
that marker gives:

| Video time (s) | Optical angle fit | Independent same-marker passages |
|---|---:|---:|
| 100-115 | 53.42 RPM | 53.53 RPM |
| 120-135 | 53.44 RPM | 53.53 RPM |
| 140-155 | 53.50 RPM | 53.53 RPM |
| 155-170 | 53.45 RPM | 53.53 RPM |

These are two extraction methods on the **same video**, not independent
experiments. An initial tracker that unwrapped all detections failed because
the marker becomes occluded; rejecting weak detections and checking the
one-marker passage count gave consistent results. The video clock is not
explicitly synchronized to the journal. Nevertheless, the independently
recorded `RPM.rpm1` means in every 10 s journal window from 100-170 s are
581.65-583.00 RPM, and the mean AHRS body yaw rate in each is between
-0.095 and +0.069 RPM. The external drive command was held at 53% in this
region. Under the rigid-gear, fixed-direction assumptions, and treating the
reported motor RPM and camera clock as correctly calibrated:

```
motor / (rotor + body yaw) ~= 582 / 53.5 ~= 10.9 : 1
```

This is **strongly consistent with 10.88:1** and not with the assumed 10:1
(which would predict roughly 58.2 rotor RPM at 582 motor RPM). It is not a
tooth-count confirmation: video-to-journal offset, phone clock, ESC pole
count/scaling, direction, body-axis alignment and potential slip still need
verification. RPM is a magnitude; the sign convention is inferred from the
model and measured RPM/gyro response. Do not silently change the gear
constant or declare 10.88 exact based on this evidence alone.

The original video reports a nominal 47 fps but has variable presentation
timestamps. In a five-second sample starting at video t=140 s, 152 frames
have median spacing 42 ms and maximum spacing 43 ms; tracking resampled from
the actual timestamps, not the nominal frame rate. The colored blade moves
once per roughly 1.12 s revolution, far slower than the video sample rate.

The journal contains no raw accelerometer/IMU frames; `VIBRATION` is an
aggregate, not a directional acceleration trace. As an alternative, regress
motor RPM against body gyro converted to RPM after 0.5-3 Hz band-pass and
requiring contiguous data. In `run-faster`, 80-90 s gives slopes 10.52 using
LinkHub's last-observed boot clock and 9.88 using receive time, with high
correlation; 50-60 s gives 11.37 and 10.23 respectively. Other windows vary
substantially (about 2.3-7.8 on that boot-clock analysis). `RPM` has no native
timestamp, the inferred boot clock is not exact, and the AP RPM backend runs
at 50 Hz and slews ESC readings. Rotor-speed variations, quantization,
filters and closed-loop feedback confound the regression. These slopes do not
independently prove either gear ratio. The video comparison is more
informative here, but retains the systematic caveats above.

For reproducibility during this investigation, the local exploratory scripts
are `tmp/gear_ratio_study.py` and `tmp/video_rotor_study.py`. The video is an
untracked experiment artifact, and its presentation timestamps should be used
rather than assuming a constant camera capture frame rate.

### RPM reporting bug found and corrected

The pinned AP DShot and BLHeli backends divide electrical RPM by pole pairs
before storing ESC motor RPM; both `ESC_TELEMETRY_9_TO_12.rpm[0]` and
`RPM.rpm1` are consequently mechanical-speed values (the latter additionally
has RPM sensor scaling/mask). In the latest experiment, their nearby values
and period averages are both around 582, not a factor of 11 apart.
`calibrate` previously treated the former as electrical and divided it by
pole pairs a second time. Corrected its watch/passive/monitor paths to use
the reported motor RPM, derive eRPM for the existing display, and estimate
relative rotor RPM using the still-assumed ratio. Historical CSVs written by
the old calibration path can have `mech_rpm` and `rotor_rpm` too low by the
pole-pair factor and their `erpm` column actually contained reported motor
RPM; archived raw telemetry has not changed. The corrected electrical value
is derived, not a separate measurement.

The parameter comments also previously described `RAWES_YAW_SLP` as a
motor-shaft slope while using a formula divided by the gear ratio. The Lua
calculation needs effective body yaw-rate response per PWM unit, not raw
motor-shaft RPM/PWM without conversion. Its slope conversion uses a fixed
1000 us span even though PWM readback normalization uses actual
`SERVO9_MIN/MAX`; this mismatch matters if limits differ. Documentation and
comments now describe the actual behavior; no flight algorithm or deployed
setting was changed.

The AP `PID_TUNING` message reports ordinary FF, but not derivative
feedforward (`D_FF`), even though AP adds both through `get_ff()` before
applying its feedforward scalar. It also does not by itself reconstruct
collective-yaw offset, mixer gates, clamps or actuator mapping. The session
analyzer now labels its trim-plus-reported-PID sum as partial rather than an
actuator command, and explicitly warns that recent diagnostic frames can
contain stale Lua values.

## Offline sensitivity experiment

`tmp/yaw_loop_study.py` closes the actual Lua observer around the Python
`AC_PID` port and the existing idealized inertial speed-governor/rigid-gear
plant. It assumes zero yaw-rate target, a linear DDFP mapping, completed rotor
runup (no I leak), 400 Hz PID, 100 Hz Lua, a 5% rotor-speed disturbance, and
illustrative gains and delays. This is **not** the real AP binary, hardware
plant, flight attitude loop, or recorded settings. It is not a tuning test.

For example, with P=0.12 and no added motor delay the post-disturbance rate
RMS is about 0.18 deg/s with fixed trim and 0.013 deg/s with 0.3 s adaptive
trim. Adding an artificial 10 ms output-to-plant delay produces large
oscillations with either fixed or adaptive trim (about 51-52 deg/s RMS);
increasing trim tau to 2 s does not eliminate them. This demonstrates that
a fast loop can oscillate without the trim observer, and that indiscriminately
slowing trim is not a sufficient remedy. It does **not** establish that the
real loop has this delay, that the gains are correct, or that those numbers
predict hardware stability. The port bypasses its heli wrapper because that
wrapper applies I leak even after rotor runup, unlike the inspected AP source.

## Capture plan and improvements to evaluate

Before any future live test, follow the current hardware owner/safety
procedures; this diary authorizes no actuation or parameter changes.

1. Capture exact firmware build/version and Lua script hash, boot/run epoch,
   complete pre-run parameter snapshot and all subsequent parameter writes.
   Include `ATC_RAT_YAW_*` (P/I/D/FF/D_FF, IMAX, FLTT/FLTE/FLTD,
   SMAX/PDMX, notches), `ATC_ANG_YAW_P`, relevant gyro filters/notches,
   `H_YAW_TRIM`, `H_COL2YAW`, `H_TAIL_TYPE`, `SERVO9_MIN/MAX/FUNCTION`,
   `RPM1_TYPE/SCALING/ESC_MASK`, `SERVO_BLH_POLES`, DDFP thrust linearization
   and battery parameters, and all `RAWES_YAW_SLP/YFF_TAU/YFF_MAX/TEL_HZ`.
2. Record timestamped PID target, actual, P/I/D/FF, PDmod and slew rate,
   servo output 9, Lua trim/readback/gyro, motor RPM, battery voltage and
   current, raw gyro and accelerometer/vibration, and independent rotor
   optical/tachometer speed. Measure actual sample intervals, missing data,
   frame and clock synchronization; attach source-clock timestamps to RPM.
3. Add explicit observer active/valid/age information, unclamped target,
   clamp/floor state and observer slope. A persistent diagnostic mask alone
   does not establish freshness. Preserve enough detail to distinguish a
   clamp from stale output or a DDFP mapping mismatch.
4. Confirm gear tooth counts mechanically and verify ESC pole conversion;
   verify video/tachometer and RPM timing against a common clock. Measure the
   unloaded/loaded steady local speed-versus-command slope and transient
   response under a controlled safe procedure, not from closed-loop output
   alone. Compare fixed trim and adaptive trim under identical conditions.
5. Consider anti-windup / adaptation gating at known actuator or observer
   saturation, correct slope and output inverse mapping, slower adaptation,
   and rate-loop gain/filter/ESC delay testing. These are candidates, not
   proven fixes; evaluate them with realistic plant data and actual AP
   before selecting or deploying a setting.

## Validation performed

- `uv run python -m pytest tests\unit\test_yaw_trim_lua.py tests\unit\test_yaw_trim_parity.py tests\simtests\test_yaw_regulation_lua.py`: 16 passed.
- Those tests exercise the actual Lua calculation and an idealized simulation
  plant; the simtest does **not** close the real ArduPilot yaw PID around a
  measured ESC/gear/rotor plant. Passing it is not evidence that the hardware
  loop is stable or the actual observer slope is correct.
- Parameter queries found no `ATC_RAT_YAW_*` snapshot in the relevant
  journal. Do not equate repository parameter defaults with recorded gains.
- The final combined analyzer, calibration, Lua-observer and simtest command
  passed 60 tests; Ruff and CLI Pyright passed. All six completed experiment
  exports were reanalyzed successfully; two have no armed data.

## Open questions

1. Is the 7-8 Hz component genuine body motion, sensor vibration, or both?
   Capture synchronized raw IMU and independent rotor motion to discriminate.
2. Is the observer's assumed PWM-to-yaw-rate slope valid for the installed
   10:1 gear and the actual ESC, under load? Does it have the correct sign,
   transient delay, voltage dependence and units?
3. Are DDFP mapping, output saturation, motor deadband, PID error filtering,
   or stale Lua diagnostics affecting the observed behavior?
4. Can a controlled offline model with the real Lua and representative PID
   show an improvement without weakening existing safety or test gates?
5. What exact pre-run parameter snapshot, raw telemetry rates, clock quality,
   and diagnostic validity flags are required for an unambiguous future run?

## 2026-11-25: offline yaw digital twin

Built `analysis/yaw_digital_twin.py`, an exploratory closed-loop model using
the current actual Lua `yaw_trim_step` via `RawesLua`, the Python `AC_PID`
port, and `simulation/torque_model.py`. I also inspected the matching
ArduPilot attitude controller, DDFP mixer and notch source under
`C:\repos\ardupilot`; the requested `C:\repos\autopilot` directory was absent.
The model is not the AP binary and has not been validated against hardware.
No hardware was connected, operated or reconfigured.

The assumed plant has a rigid gear, fixed mean rotor speed, inferred
motor-RPM-to-throttle scale, existing governor/inertia defaults, and a 5 ms
actuator delay. The assumed gear ratio is 10.88:1, not a measurement.
The controller runs at 400 Hz, the Lua observer at 100 Hz, with completed
rotor runup and a simplified true-heading-to-rate loop (P=5.8). The active
DDFP mapping is linear, without collective-yaw offset or voltage compensation.
Yaw rate P=0.12, I=0.018, error filter 15 Hz, zero D/FF/D_FF, and Lua
trim tau=0.3 s are assumptions, not recovered experimental readbacks.
The direct PID port avoids the Python heli wrapper's unconditional yaw-I
leak, which differs from AP after rotor runup. The sensor-disturbance
hypothesis adds an 8.3 Hz signal to gyro rate but uses true body heading;
the torque hypothesis applies an 8.3 Hz external torque to the modeled hub.
The full GUIDED attitude loop, sensor timing, ESC dynamics, varying rotor
speed, gyro filter chain and Lua scheduling are not identified here.

### Fit and observations

Using `20261118T151819Z_anchored-now_220c1c2b`, the armed 140-146 s rough
window has yaw standard deviation 19.26 deg/s, PID P 0.03643, trim 0.00425,
output readback 0.03699, and motor RPM 28.56. The 152-156 s smooth window
has yaw 3.16 deg/s and PID P 0.00681. The later 164-166 s rough window has
yaw 19.09 deg/s and P 0.03523, but only 0.75 s contiguous gyro coverage,
and no usable 0.6 s paired phase blocks: it is weak corroboration, not an
independent model validation. Windows use receive time and fresh armed
heartbeats; diagnostic values may still be stale.

Each hypothesis fits only its sinusoidal excitation amplitude to rough
yaw standard deviation; frequency and magnitude therefore do not validate
the model. The smooth window is fitted separately (0.150 rad/s sensor
disturbance or 0.159 N m hub torque, versus 1.053 rad/s or 1.091 N m in
the rough window). This does not predict the smooth spectrum or explain
why collective changes excitation.

Both rough fits reproduce 19.26 deg/s measured yaw, but the sensor hypothesis
predicts 48.92 deg/s actual body motion and 88.7 RPM motor variation, while
the torque hypothesis predicts 19.26 deg/s and 34.9 RPM. The observed RPM
variation is 28.6 RPM. RPM reporting/filtering and fixed-rotor assumptions
are not characterized, so this discrepancy cannot establish which hypothesis
is correct. The rough output-to-gyro phase is about 141 degrees from only
two short blocks; modeled phases are about 139 and 142 degrees respectively.
Neither similar phase nor the large PID response proves the source of the
oscillation.

### Strategies tried, not tuning recommendations

- Fixed trim or a 2 s trim time constant only slightly reduces the forced
  fast oscillation in both scenarios. In the model a 5% rotor-speed step
  without periodic forcing is tracked by adaptive trim; permanently fixed
  trim leaves an approximately -0.30 degree mean heading offset in the
  measured post-step interval. This is a model-specific tradeoff.
- Halving rate P increases measured oscillation under both imposed
  disturbances, and increases actual motion in the torque scenario.
  Higher P reduces measured oscillation at 5 ms assumed delay, but a 10 ms
  delay produces severe modeled instability and roughly 41% output-floor
  time. Neither gain change is justified without a measured plant and delay.
- An 8.3 Hz error notch reduces modeled actuator activity. Under the sensor
  hypothesis it reduces actual body yaw to about 3.7 deg/s while measured
  yaw remains about 44.7 deg/s; under the torque hypothesis actual yaw
  increases to about 37.9 deg/s. Some larger delays are unstable. Filtering
  the response is therefore not necessarily correcting physical motion.
- These outputs assume a sinusoidal forcing and simplified plant. They do
  not establish that the real oscillation is caused by gyro vibration,
  external torque, loop instability or trim, nor select a safe remedy.

### Port correction and verification

The Python static notch had reversed attenuation and incorrect coefficients:
a nominal 30 dB notch amplified its center frequency by approximately 31.6
times. Corrected the coefficients, bandwidth-Q equation, invalid-frequency
bypass, and constant-input reset against AP's `NotchFilter.cpp`.
Dynamic notch retuning is still not represented. This is a Python-model
correction, not a change to ArduPilot or flight settings.

The focused notch, twin, Lua-observer/parity and yaw-simtest run passed
23 tests; Ruff and CLI Pyright passed. The experiment report can be recreated:

```
uv run python -m analysis.yaw_digital_twin --experiment .\simulation\logs\linkhub\experiments\20261118T151819Z_anchored-now_220c1c2b\mavlog.json --output .\simulation\logs\linkhub\experiments\20261118T151819Z_anchored-now_220c1c2b\yaw_twin_report.json
```

Next priority is synchronized raw IMU and independent body/rotor motion,
actual AP parameters and script hash, plus safe independent characterization
of motor output response and delay. These are needed to identify the plant,
discriminate forcing mechanisms and assess margins before any live tuning.

## 2026-11-25: experiments now capture parameters and scripts

Every LinkHub experiment now saves, at start, the full parameter table
(`parameters.json`, decoded from MAVFTP `@PARAM/param.pck`, with firmware
defaults where they differ), every `/APM/scripts/*.lua` with its SHA-256, and
`AUTOPILOT_VERSION`; arm and motor controls stay locked until it completes
(see `design/linkhub.md#experiments`). This closes capture-plan item 1 for
future runs; earlier experiments still lack these readbacks.

A check on the bench test Pixhawk (USB, nothing attached; not the flight
vehicle) captured 1074 parameters in about 1 s, all matching a classic
`PARAM_VALUE` read except the live `STAT_RUNTIME` counter. That board has
`ATC_RAT_YAW_P=0.18`, `I=0.018`, `FLTE=0`, `FLTD=10`, `RAWES_YFF_TAU=0.3` and
`RAWES_YAW_SLP=0`, and its `rawes.lua` (81,578 bytes) differs from the repository
copy. The digital twin assumed yaw P 0.12 and a 15 Hz error filter; rerun it
with the flight vehicle's captured values before drawing further conclusions.

## 2026-11-25: correction — vehicle timestamps, observer replay

Correction: `RAWES_DIAG` (`DEBUG_FLOAT_ARRAY`) **is** vehicle-timestamped.
`rawes.lua` writes its boot time into `time_usec` (ms resolution), on the same
clock as `ATTITUDE_QUATERNION.time_boot_ms` and `SERVO_OUTPUT_RAW.time_usec`.
Earlier entries placed diagnostic samples by LinkHub receive time, whose
spacing for the same samples ranges from about 1 ms to 0.56 s. `PID_TUNING`
is the only stream used here without a vehicle timestamp. The trim/output
harmonic figures in earlier entries (0.0032 trim, 0.0489 output at 8.3 Hz)
are superseded by those below.

Delivered rates (rough window, Wi-Fi profile): attitude/servo ~203 Hz of
300 requested, `PID_TUNING` 122 of 200, diagnostics 11.5 of ~19 emitted
(51–56 ms vehicle spacing, ~37% lost). All streams drop out together in
bursts of up to ~0.5 s: only ~60% of the rough window has dropout-free
200 Hz attitude and servo coverage. Native USB is auto-assigned the slow
Radio profile.

`analysis/yaw_digital_twin.py` now:

- uses vehicle clocks for diagnostics, attitude and servo, and labels the
  time base of every stream in the report;
- finds the oscillation frequency from the vehicle-timed gyro: **8.58 Hz**
  in both rough windows (21.8 and 24.4 deg/s amplitude), not the assumed
  8.3 Hz; the smooth window peaks at 9.38 Hz with only 1.5 deg/s;
- replays the actual `rawes.lua` `yaw_trim_step` at 100 Hz on vehicle-timed
  servo 9 PWM and gyro, segment by segment between dropouts, seeded from the
  recorded `YFF_T`;
- takes model values from `parameters.json` when present, otherwise from the
  replay or measurements, and records each field's provenance.

Replay results (`20261118T151819Z_anchored-now_220c1c2b`):

- The gyro the observer used (`YFF_GZ`) matches attitude yaw rate within
  1.1 deg/s RMS at 0 ms lag, confirming clock alignment and that Lua sees the
  AHRS rate.
- The fitted PWM→throttle map is 1000 µs minimum, ~1002 µs span, i.e. the
  observer used `SERVO9_MIN/MAX` 1000/2000.
- With the `rawes.lua` defaults (τ 0.3 s, slope 0.504), the replay reproduces
  the recorded trim to 0.00065 RMS (rough; trim std 0.0042) and 0.00021
  (smooth). Fitting τ and slope gains little and gives inconsistent slopes
  (0.26 vs 0.35), so the slope is not identifiable from these data; the
  model keeps the defaults.
- At 8.58 Hz in the rough window, the output oscillates with amplitude
  0.040, the recorded trim with 0.0022, the replayed trim with 0.0028. The
  observer's first-order filter passes ~6% at 8.6 Hz with τ 0.3 s, matching
  this ratio. **The trim ripple is the observer's passive low-pass of its own
  input; it is ~5% of the output oscillation.** The fast oscillation lives in
  the PID/plant loop. The smooth window's 9.38 Hz lies above the ~9.3 Hz
  Nyquist limit of the diagnostic sampling, so its trim amplitude is
  unreliable.

The strategy comparisons are qualitatively unchanged at 8.58 Hz: pinned or
slow trim reduce modeled measured yaw only from 19.3 to ~18.4–18.7 deg/s;
half P worsens it; higher P helps only at ≤5 ms assumed delay and is unstable
at 10 ms; the notch still splits by hypothesis. Yaw gains remain assumptions
for this experiment (it predates the parameter snapshot).
