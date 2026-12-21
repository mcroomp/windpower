# LinkHub Capture - native iPhone client

SwiftUI/AVFoundation replacement for LinkHub's phone camera page. The desktop
camera panel remains unchanged. iOS 17 or later; the initial hardware target is
iPhone 13 mini. No third-party dependencies or project generator are required.

## Build and install on your own iPhone

1. Open `CameraCapture.xcodeproj` in Xcode.
2. In Xcode Settings > Accounts, add your Apple account.
3. In the CameraCapture target's Signing & Capabilities, select your Personal
   Team and enable automatic signing. Change `com.mcroomp.cameracapture` if
   Xcode requires a unique bundle identifier.
4. Connect the iPhone by USB, unlock it, and accept Trust This Computer.
5. Enable Settings > Privacy & Security > Developer Mode on the iPhone
   (pairing may be needed before the option appears), restart, and confirm.
6. Select the iPhone as Xcode's run destination and press Run. If prompted,
   trust your developer identity in Settings > General > VPN & Device Management.

A free Personal Team can install on your own devices without App Store review.
Free provisioning normally expires after seven days; rebuild/reinstall from Xcode.
Apple Developer Program membership is needed for TestFlight/App Store distribution.
Device pairing, signing, and on-device camera validation are not automated here.
The installed app is named LinkHub Capture; the Xcode project and scheme remain
`CameraCapture`, with bundle identifier `com.mcroomp.cameracapture`.

For crash diagnosis, keep the matching Debug app bundle and dSYM and run with
Xcode's debugger attached. With command-line LLDB, `device process attach`
completes asynchronously: keep LLDB interactive and wait for the actual
`SIGSTOP` attachment event before issuing `process continue`. Chaining attach
and continue in batch mode can run continue before attachment finishes and
exit the debugger instead of monitoring the app.

Unsigned build and host-side tests, from the repository root:

```sh
swift test --package-path cameracapture/nativeios
xcodebuild -project cameracapture/nativeios/CameraCapture.xcodeproj \
  -scheme CameraCapture -configuration Debug \
  -destination 'generic/platform=iOS' \
  -derivedDataPath cameracapture/nativeios/build \
  CODE_SIGNING_ALLOWED=NO build
```

Tests exercise actual AVAssetWriter fragmented output at 120 and 240 frames per
second using synthetic frames and PCM audio. They read back video samples, decode
AAC, verify real-time audio/video alignment, and check embedded UTC clock anchors.
These tests do **not** certify an iPhone's sustained capture performance or UTC accuracy.

### Native-core end-to-end test (macOS)

This runs the production Swift recorder, durable spool, and HTTP client against
the actual Rust service. It generates synthetic video and microphone PCM instead
of accessing an iPhone camera; it does not exercise the iOS UI, camera hardware,
permissions, or screen locking. Xcode, Cargo, FFmpeg/ffprobe on `PATH`, and working
public NTP access are required. No vehicle or simulator runtime is needed.

From the repository root, build and start a dedicated, loopback-only LinkHub:

```sh
cargo build --manifest-path linkhub/Cargo.toml -p linkhub --locked
linkhub/target/debug/linkhub serve \
  --connection udpin:127.0.0.1:18998 --listen 127.0.0.1 --port 18999 \
  --data-dir simulation/logs/test_native_camera_e2e
```

In another terminal:

```sh
CAMERA_CAPTURE_LINKHUB_E2E_URL=http://127.0.0.1:18999 \
  swift test --package-path cameracapture/nativeios \
  --filter nativeCameraUploadsToRustEndToEnd
```

The opt-in test runs sequential 120-frame-per-second H.264 and
240-frame-per-second HEVC cases, both with AAC. It checks public NTP queries,
experiment-start/stop heartbeat instructions, ordered uploads, duplicate chunk
retries, acknowledgement recovery from disk, final upload after experiment stop,
phone artifact completion, exact timestamped-source preservation, artifact
downloads, and playback frame/audio sample counts. The fixture also simulates
an NTP correction to test clock-epoch changes. Normal `swift test` skips this
test when the environment variable is absent.

Stop the dedicated service with Ctrl+C afterward. Saved experiments remain
under its data directory for inspection. Vehicle snapshots/onboard-log tasks
can report missing vehicle data in this hardware-free run; they are not the
phone test's acceptance criteria. No arming or motor commands are sent.

## Pair with LinkHub

Run LinkHub with LAN listening using its
[normal service commands](../../linkhub/README.md). In the disconnected app,
tap **Scan LinkHub QR** and point the phone at the QR in the desktop camera dialog.
The native scanner extracts the advertised HTTP address and closes without
connecting. With HTTPS enabled, the QR remains an HTTPS browser camera link and
also carries the native HTTP address; without HTTPS, the QR is a direct HTTP
address for the native app. The HTTP port is taken from LinkHub's actual listener,
not guessed from the HTTPS port.

Invalid codes show an error and leave pairing unchanged. Camera permission is
needed for scanning; unsupported/restricted devices can enter the URL manually.
Alternatively, enter LinkHub's printed HTTP LAN URL; `/camera` is optional.
Allow Camera, Microphone, and Local Network access when iOS prompts. Recording
requires microphone permission; the app does not silently fall back to video-only.

**Native capture uses HTTP on trusted local Wi-Fi.** Audio, video, thumbnails, and
experiment commands are not encrypted or authenticated by TLS. No certificate
or fingerprint entry is needed. Do not use this mode on public/untrusted Wi-Fi
or expose LinkHub to the Internet. The app rejects public HTTP destinations and
redirects; that is a scope restriction, not protection from a malicious LAN peer.
It accepts private/link-local/loopback IPv4 and IPv6, `.local` names, and
unqualified hostnames. Its ATS settings declare local networking and narrowly
scoped IP-range HTTP exceptions, not a global arbitrary-loads exemption.

For a numeric LAN IP, start LinkHub with `--ip` (or an explicit `--listen IP`)
so the QR advertises that address. Browser capture still requires HTTPS and its
normal certificate acceptance; the native app never uses that HTTPS endpoint.

Tap **Connect and keep screen awake**. While connected, including while waiting
for experiments, `UIApplication.isIdleTimerDisabled` prevents automatic locking.
Disconnect restores normal idle locking. Manual locking, calls, camera
interruptions, and switching to the background can still interrupt capture;
the app disconnects and reports the interruption. Reconnect after returning.
Disconnected uploads only continue while the app remains foregrounded.

## Capture and recordings

- Select a physical lens, native SDR format, supported frame rate, HEVC/H.264,
  and bitrate in megabits per second. Apply settings before an experiment.
  The format list includes separate native variants rather than pretending that
  resolution and frame-rate limits are independently combinable.
- HEVC at 50 megabits per second is the starting preset, not a guarantee of
  optimal quality for every format. Choose bitrate based on motion/detail,
  storage, and delivered network throughput. At 100 megabits per second,
  video is approximately 750 MB per minute.
- Optional shutter control accepts a denominator (for example `1000` means
  1/1000 second). Blank uses automatic exposure; manual shutter retains current
  ISO. Short shutter duration requires bright light.
- Settings are locked while recording/finalizing. The video uses the sensor's
  native landscape orientation; hold the phone landscape for upright footage.
  Stabilization is disabled to avoid hidden crops and high-frame-rate conflicts.
- LinkHub experiments automatically start and stop recording. There is no local
  experiment-start or motor/vehicle control in this app.
- Recordings contain SDR video and mono AAC microphone audio at 48 kHz and
  128 kilobits per second. Audio keeps its capture timestamps; high-frame-rate
  video plays in real time, not as slow motion. Dropped audio buffers are reported,
  and a recording with no accepted audio is an explicit failure.
- HDR/Dolby Vision, ProRes, external storage,
  arbitrary frame-rate entry, and smooth live streaming are not included
  in this initial implementation. Preview uses the existing thumbnail protocol.
  There is no claim of parity with every mode in Apple's Camera app.
- The main screen is camera-first: live preview, recording/connection state,
  delivered frame rate, microphone state, upload backlog, and one connection
  button. The settings button opens pairing, camera controls, clock diagnostics,
  and drop counters. Recording still starts/stops only through LinkHub experiments.
- Temporary video buffers and upload indices live under Documents/Recordings,
  excluded from device backups and not exposed through Files sharing. Native
  initialization/media fragments are concatenated into one local MP4 and uploaded
  in order, split into at most 8 MiB requests (below LinkHub's 64 MiB request
  limit). Every fragment is synchronized to disk before becoming uploadable.
  Upload acknowledgements are persisted separately; reconnecting resumes pending
  chunks for the same server without duplicating acknowledged bytes.
- After LinkHub acknowledges every fragment including the final marker, the app
  automatically removes that recording's entire buffer, index, and timing JSON.
  Startup also cleans up recordings whose final acknowledgement was already saved.
  Existing fully uploaded recordings are removed under the same policy.
- Failed or incomplete uploads keep their temporary buffers. HTTP client errors other than timeout
  or rate limiting block that recording's uploads until reconnect; network and
  server failures retry with a visible error. A partial recording after process
  termination is retained but not falsely marked finalized.
- There is no local recording library or export UI. Retrieve recordings from
  LinkHub. Interrupted or rejected uploads can still occupy phone storage until
  they successfully finish; they are not silently discarded.

The authoritative registration, experiment, upload, finalization, and recording
verification contract is [LinkHub phone video](../../design/linkhub.md#phone-video).
After experiment stop, each newly accepted fragment resets LinkHub's
120-second upload inactivity timeout, so a slow but progressing upload can
finish without a fixed overall deadline. Retries of already received fragments
and camera heartbeats do not extend it. A gap of 120 seconds without a new
fragment can still close the upload. A rejected upload leaves its temporary
buffer on the phone and reports an error; reconnecting retries it, but cannot
reopen an expired server upload session.
LinkHub still needs
FFmpeg for its lossless finalization. Existing desktop recording-verification
gates are unchanged and depend on fresh video persisted on the **server**, not
merely a heartbeat or local master.

## Upload profiling in the LinkHub journal

The app collects `URLSessionTaskMetrics` in memory for each video-upload attempt,
including failed attempts and duplicate retries. It sends diagnostics only after
the recording's final fragment has been acknowledged. No profiling requests are
sent between that recording's video fragments.

After upload, the app reads LinkHub's current run ID from `GET /v1/status` and
posts batches of up to 100 events to `POST /v1/diagnostics/events`:

- source: `cameracapture.ios`;
- event: `camera.upload.chunk`, category: `camera.upload`;
- correlation ID: experiment UUID;
- fields: stream, chunk sequence, body bytes, final marker, total elapsed seconds,
  HTTP status or error, and per-transaction DNS, connection, TLS, request-send,
  acknowledgement-wait, and response-read durations;
- transaction details also include actual request-body bytes sent, connection
  reuse, network protocol, and whether the connection was cellular.

Missing platform timing values are omitted, not reported as zero. Effective
request throughput in megabits per second is `8 * bytes / elapsed_seconds / 1e6`;
this includes request overhead and acknowledgement wait, not just radio time.
Acknowledgement wait includes server processing and network latency: it does not
isolate LinkHub's disk-flush time.

Stable instance/sequence IDs allow LinkHub to deduplicate a retried diagnostic
batch. Profiling is best-effort: samples are not persisted across app termination
or reconnection, and failed diagnostic delivery is shown explicitly without
preventing video-buffer cleanup or retransmitting the video. A recording that
never reaches its final acknowledgement does not send its profiling batch.

These are late-arriving records in the live LinkHub journal. They are **not**
automatically included in an already-saved experiment export whose window ended
at experiment stop. Filter journal diagnostics by source and correlate by the
experiment UUID/stream. No video or audio payload is included in diagnostic events.

## NTP and per-frame UTC

On Connect, the app queries `0.pool.ntp.org`, `1.pool.ntp.org`, and
`2.pool.ntp.org` concurrently using UDP port 123, with a four-second timeout per
server, and selects the valid response with the lowest round-trip delay.
The phone needs Internet access and approximately correct calendar time.
Initial synchronization must succeed before connecting; it is refreshed every
60 seconds. A failed refresh displays a holdover warning. Existing recordings
continue with the last clock sample; a new recording requires a sample no more
than 120 seconds old.

Capture timestamps are converted from the capture session's clock into the
monotonic host clock, then mapped to NTP-derived UTC. Callback arrival and upload
receipt time are not used as frame timestamps. An anchor is recorded on the first
accepted video frame, at least every two seconds of accepted video, and after
each clock refresh. UTC corrections can cause discontinuities between clock
epochs; use the adjacent anchor from the applicable epoch rather than assuming
one wall-clock offset for the whole recording.

Each finalized original MP4 contains standard ISO BMFF version-1 `prft` boxes:
video track ID, NTP64 UTC, and the corresponding track media timestamp. A
companion `uuid` box (`e64b8701-23a9-4b6a-9b82-9a4f18ce4d31`) holds JSON provenance
and quality estimates. The same JSON is buffered as `timing.json` beside the
MP4 until upload completes. Use the server's timestamped source MP4 for permanent
timing metadata. Clock boxes are appended after media, without
moving fragment offsets. The media timebase is read from the actual MP4, not
assumed from frame rate; raw track media time is not necessarily a player's
zero-based playback time. In particular, AVFoundation normalizes fragmented
capture timestamps even without an edit list. For these originals, convert its
reported sample times back to the raw timeline using the first sample and
`firstMediaTime`; other demuxers may already expose raw timestamps. Audio
priming and edit lists can also affect playback-time interpretation.

For an original-track sample at media tick `m`, select the latest anchor in media
time not after it, with media tick `a`: `UTC(m) = UTC(a) + (m - a) / timescale`.
The JSON anchor's media tick is `firstMediaTime` plus its source timestamp delta
from the first anchor, rescaled to `mediaTimeScale`. Gaps/dropped frames retain
their timestamps. Audio shares the recording's capture timeline; it does not
need a separate wall clock.

Public NTP is unauthenticated and network asymmetry can bias it. The displayed
estimate combines half the measured network delay with server root delay and
dispersion. Holdover adds a 100-parts-per-million allowance, **not** a measured
oscillator bound or accuracy guarantee. Neither timestamp resolution nor a high
frame rate establishes sub-frame UTC accuracy.

LinkHub preserves timestamped uploads as `video-<stream>.source.mp4` before
publishing its indexed playback copy. Use that exact original for UTC analysis:
FFmpeg can strip clock boxes or change the playback copy's track timebase.
See the [server preservation contract](../../design/linkhub.md#phone-video).

## On-device acceptance checklist

Before relying on this app for experiments:

1. Scan the desktop camera QR with HTTPS enabled and disabled, cancel a scan,
   and scan invalid/public-address codes. Confirm the advertised HTTP port,
   no automatic connection, and rejection of cross-host embedded addresses.
   Verify camera/microphone/local-network permissions, numeric-IP and `.local` connections,
   and registration in the expected desktop camera panel.
2. Leave it connected beyond the phone's normal Auto-Lock interval; verify the
   display stays awake both while waiting and recording. Disconnect and verify
   normal locking returns.
3. Check available modes on the iPhone 13 mini; test its highest useful frame rate
   and 4K modes separately. Apply each format's maximum rate (including 240 when
   advertised), then switch back to 30 and reapply without a crash. Capture uses
   AVFoundation's exact rational frame-duration limits at rate endpoints rather
   than rounded floating-point reciprocals. Inspect saved video dimensions, sample timestamps,
   frame count, visual detail, microphone sound, lip/signal synchronization, and
   dropped-frame/audio counters. A format's advertised
   rate alone is not proof of delivered performance.
4. Start/stop real LinkHub experiments; require fresh server-persisted recording
   verification and successful FFmpeg finalization. Confirm MP4 playback/seeking
   and experiment changes produce separate recordings.
   Verify the server's timestamped source contains clock metadata and maps frames
   to UTC against an independent timed
   visual/audio reference. Test NTP denial and refresh failures, including the
   stale-clock gate for new recordings.
5. Test brief Wi-Fi loss, reconnect, server rejection, manual lock/backgrounding,
   low storage, and sustained high-rate capture/thermal warnings. Verify buffers
   survive retries but disappear after the final acknowledgement, including after
   an app restart. Confirm uploaded recordings remain downloadable from LinkHub.

## App Store and TestFlight

This is a development application, not an App Store-ready submission.

1. Enroll in the [Apple Developer Program](https://developer.apple.com/programs/)
   (currently US$99/year or local equivalent). Use your individual account or
   an organization account; organization enrollment may require a D-U-N-S number.
2. Register the final bundle identifier and create an App Store Connect app.
   Select the paid team in Xcode and configure distribution signing.
3. Finish release presentation: review the supplied app icon, screenshots, description,
   support URL, public privacy-policy URL, category, age rating, and review notes.
4. Review App Store privacy answers against actual behavior: audio/video is temporarily
   buffered locally until upload succeeds and transmitted to a user-selected server along with a phone label,
   random camera identifier, and experiment IDs. Do not automatically claim
   "Data Not Collected" because the destination is on a LAN. There is no analytics
   or advertising SDK. `PrivacyInfo.xcprivacy` declares the app's required-reason
   API use; it does not replace the App Store Connect disclosures. Public NTP
   servers receive time queries from the phone's network address.
5. Answer encryption/export-compliance questions based on the actual build.
   Native LAN traffic uses HTTP; do not claim HTTPS protection. Explain the
   local-only HTTP/ATS exceptions in review notes and assess release security
   requirements before public distribution.
6. Archive a signed Release build in Xcode, validate, and upload to App Store
   Connect. Start with TestFlight; external testers may require beta review.
7. Give reviewers usable setup instructions and a reviewable environment.
   This app depends on LinkHub: a physical-device demonstration video showing
   pairing and experiments, and any requested access/hardware, may be required.
   Reviewers cannot reach your private home LAN. Resolve the review-access
   plan before submission rather than hiding the dependency.
8. Complete on-device acceptance and submit for App Review. Approval is not
   guaranteed. Keep the deployment SDK within Apple's current submission rules.

Apple references:
[submission](https://developer.apple.com/app-store/submitting/),
[privacy details](https://developer.apple.com/app-store/app-privacy-details/),
[complete review](https://developer.apple.com/help/app-review/before-submitting-for-review/complete-review/).
