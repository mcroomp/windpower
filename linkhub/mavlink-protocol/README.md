# mavlink-protocol

The MAVLink `ardupilotmega` dialect LinkHub speaks, generated at build time
with `mavlink-bindgen` on top of `mavlink-core`, the same pair the `mavlink`
crate is made of. The difference is the XML: instead of the snapshot bundled in
the `mavlink` crate, it is [ArduPilot's own](https://github.com/ArduPilot/mavlink)
definitions, vendored in [definitions/](definitions) at the exact commit that the
ArduPilot release under test builds from. LinkHub's message and enumeration set
therefore matches the firmware's instead of an unrelated upstream snapshot.

The default `codec` feature exposes `mavlink_protocol::codec`, which owns binary
framing, typed-message JSON conversion, and concrete enum/bitmask JSON adapters.
Callers may construct and match generated types, but must route MAVLink
serialization through the codec so its code generation is reused across
application rebuilds. See the [architecture owner](../../design/linkhub.md#mavlink-value-representation)
for the boundary and wire representation.

Command, parameter and message transactions, transport interfaces, MAVFTP and
DataFlash drivers, and transfer accounting live in LinkHub's
[protocol module](../src/protocol/mod.rs), not this crate. Changes to those
operations therefore reuse the compiled dialect and concrete codec. See the
architecture owner above for the complete ownership boundary.

[ARDUPILOT_VERSION](ARDUPILOT_VERSION) records the pin and a SHA-256 per file:

```text
tag=Copter-4.7.1
mavlink_commit=288b907c384a892c8519bfe271682424b1e1a3a0
sha256.ardupilotmega.xml=...
```

`tag` must equal `ARDUPILOT_TAG` in [simulation/Dockerfile](../../simulation/Dockerfile),
and the files must be unmodified; `cargo test -p mavlink-protocol` fails when
either drifts. The files are exact copies (marked `-text` in `.gitattributes`):
never edit them by hand.

## Moving to a new ArduPilot release

1. Change `ARDUPILOT_TAG` in `simulation/Dockerfile` (see its notes).
2. Re-vendor the definitions:

   ```powershell
   uv run python scripts/update_mavlink_definitions.py
   ```

   It reads the tag from the Dockerfile, resolves the `ArduPilot/mavlink` commit
   that ArduPilot tag pins as `modules/mavlink` through the GitHub API
   (`GITHUB_TOKEN` avoids the unauthenticated rate limit), downloads
   `ardupilotmega.xml` and everything it includes at that commit, and rewrites
   `ARDUPILOT_VERSION`. Pass `--tag <tag>` to override the Dockerfile.
3. Build and test LinkHub, regenerate the checked protocol artifacts
   (`cargo run -p linkhub-clientgen`, see [../README.md](../README.md)), and fix
   any Python, TypeScript or Rust caller of a message or enumeration member the
   new definitions renamed or removed.

`uv run python scripts/update_mavlink_definitions.py --check` verifies the vendored
files against GitHub without changing anything.

## Build dependencies

`mavlink-core` and `mavlink-bindgen` come from
[mavlink/rust-mavlink](https://github.com/mavlink/rust-mavlink) through crates.io
at the same release, specified in [Cargo.toml](Cargo.toml). The generator must
support the pinned ArduPilot definitions, including enum fields of different
widths.
