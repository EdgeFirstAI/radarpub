# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Changed

- PointCloud2 field datatypes come from the `edgefirst-schemas` `sensor_msgs::point_field` constants instead of a local enum (EDGEAI-2200).
- Dependencies updated to their latest semver-compatible releases, including Zenoh 1.10.2, tokio 1.55.1 and edgefirst-schemas 4.2.0. Profiling with Tracy now needs a Tracy 0.15.0 profiler

### Fixed

- The service could stay running but stop publishing and responding when Zenoh peers connected or disconnected, because of a deadlock in Zenoh 1.10.0 and 1.10.1

## [1.9.0] - 2026-10-07

Removes radar point mirroring (EDGEAI-2021). A leftover `MIRROR` entry in `/etc/default/radarpub` is ignored; passing `--mirror` on the command line is now an error.

### Changed

- Dependencies updated to their latest semver-compatible releases, including tokio 1.53.2 and hyper 1.12.0

### Removed

- The `MIRROR` / `--mirror` option; radar points are always published in the sensor's right-handed frame, orientation is expressed through TF, and mirroring is a view option in the web UI (EDGEAI-2021)

## [1.8.0] - 2026-09-29

The `eth` and `net` library signatures change without compatibility shims; radarpub ships as an application and these modules are internal to its binaries and examples.

### Added

- `TARGETS_LATENCY` and `CUBE_LATENCY` (`--targets-latency`, `--cube-latency`): sensor processing latency in nanoseconds subtracted from the receive time to estimate acquisition time, default 110 ms (EDGEAI-1942)

### Changed

- The Zenoh sample timestamp equals `header.stamp` on `radar/targets`, `radar/clusters`, `radar/cube`, `radar/info` and `tf_static` (EDGEAI-1942)
- `radar/targets` is stamped from the kernel receive time of the first CAN frame of the target list instead of the time parsing finished (EDGEAI-1942)
- `radar/cube` `header.stamp` is host time from the kernel receive time of the start-of-frame packet instead of the radar's power-on clock; the sensor time remains in `RadarCube.timestamp` (EDGEAI-1942)
- `radar/clusters` uses the stamp of the newest target list instead of reading the clock again (EDGEAI-1942)
- `radar/info` and `tf_static` are re-stamped at each republish instead of keeping the startup time (EDGEAI-1942)
- Track lifetimes run on `CLOCK_MONOTONIC`, so wall-clock steps no longer affect tracking (EDGEAI-1942)
- Port 50063 uses the same batched `recvmmsg` receiver as port 50005 and waits on socket readiness (EDGEAI-1942)
- Dependencies updated to their latest semver-compatible releases, including Zenoh 1.10.1
- Library API: `net::port5` and `net::port63` send `net::Datagrams` (packets with per-packet receive times) instead of `Vec<u8>`; `eth::RadarCubeReader::read` takes the packet receive time; `eth::RadarCube` and `can::Frame` carry `rx_time` (EDGEAI-1942)

### Fixed

- The 2 MiB UDP receive buffer is requested with `SO_RCVBUFFORCE`, falling back to `SO_RCVBUF`; the default `net.core.rmem_max` silently capped it at 208 KiB, dropping radar cube packets. A warning is logged when the granted size is smaller than requested (EDGEAI-1942)
- Rustdoc build with `-D warnings` failed on an unescaped `Complex<i16>` in the `RadarCubeReader` documentation
- Documentation referred to the removed `drvegrd-rerun` binary; it now points to the `radar_viewer` and `zenoh_viewer` examples

### Removed

- Orphaned `src/rerun.rs`, which no build target compiled since the viewers moved to `examples/` in 1.6.0

## [1.7.2] - 2026-09-07

Patch release for EDGEAI-1094. Argument parsing only; no wire-format or
configuration-key changes from 1.7.1.

### Fixed

- Empty environment variables in `/etc/default/radarpub` (`KEY=""`) are now
  treated as unset so the documented default applies instead of failing to
  start (EDGEAI-1094)

## [1.7.1] - 2026-08-31

### Fixed

- CI: Remove obsolete DCO Actions workflow; DCO is enforced by the GitHub App
- CI: Run SBOM via `workflow_call` from Release (no longer wait on a separate
  SBOM check that may be missing if the workflow was inactive); add
  `workflow_dispatch` for manual SBOM runs

## [1.7.0] - 2026-08-31

### Changed

- Attach a Zenoh source timestamp on published radar and `tf_static`
  samples so the recorder can use publisher time instead of receive time.
- Set the Zenoh session namespace to the system hostname and drop the `rt/`
  prefix from default key expressions. Wire keys are `{hostname}/radar/…`
  and `{hostname}/tf_static` (EDGEAI-1396).
- Upgrade `edgefirst-schemas` from 1.5.2 to 4.0.0: replace `serde_cdr`
  serialize/deserialize with builders, `from_cdr`/`into_cdr`, and O(1)
  accessors (EDGEAI-1428)
- Refresh crate dependencies (zenoh 1.10, ndarray 0.17, nalgebra 0.35,
  clap 4.6, tokio 1.53, tracy 0.12/0.19, rerun 0.36)
- Raise MSRV to 1.95 (`package.rust-version`) to match `rerun` 0.36 and
  the rest of the refreshed dependency set

### Fixed

- Use wall-clock time (`CLOCK_REALTIME`) for all ROS 2 Header timestamps instead
  of `CLOCK_MONOTONIC_RAW`, enabling temporal synchronization across EdgeFirst
  services (fusion, webui, rosbag correlation) (EDGEAI-1397, EDGEAI-1131)
- Add Y2038 overflow guard for `builtin_interfaces::Time` (sec is `i32`)
- Derive RadarCube `header.stamp` from sensor capture time (Unix μs) when available

## [1.6.3] - 2026-02-26

### Added

- `radarpub.default`: Complete systemd EnvironmentFile with all configuration options and documentation, included as a release artifact

### Changed

- **Environment variable names**: Use short uppercase names (e.g. `CENTER_FREQUENCY` instead of `EDGEFIRST_RADARPUB_CENTER_FREQUENCY`) for easier systemd EnvironmentFile configuration
- Improved argument help text with consistent capitalization and clearer descriptions

### Fixed

- SBOM workflow: Pin CycloneDX CLI to v0.30.0 to prevent SHA256 checksum mismatch when new versions are released

## [1.6.2] - 2025-01-28

### Changed

- **Binary renamed**: `radarpub` → `edgefirst-radarpub` for consistency with EdgeFirst naming convention
- **Release artifact format**: Changed from `.tar.gz` archives to raw binaries
  - Binaries now published as `edgefirst-radarpub-linux-x86_64`, `edgefirst-radarpub-linux-aarch64`, etc.
  - Matches the format used by lidarpub and edgefirst-imu
- **CI/CD improvements**:
  - Simplified build workflow to match lidarpub patterns
  - Uses `lewagon/wait-on-check-action` for release coordination
  - Uses `dawidd6/action-download-artifact` for cross-workflow artifact downloads

## [1.6.1] - 2025-01-28

### Changed

- **CDR serialization migration**: Replaced direct `cdr` crate usage with `edgefirst_schemas::serde_cdr` API
  for consistent ROS2 message serialization across EdgeFirst components
- **Dependencies updated**:
  - edgefirst-schemas v1.4.0 → v1.5.2 (provides serde_cdr API)
  - Removed direct cdr dependency (now internal to edgefirst-schemas)
- **CI/CD improvements**:
  - Simplified test workflow (removed cross-compilation from tests, build handles that)
  - Updated SBOM generation with cargo-cyclonedx output handling
  - Fixed GPL license check to allow OR-alternatives (Apache-2.0 OR LGPL-2.1 OR MIT)
  - Updated SonarCloud configuration for EdgeFirstAI organization

### Added

- TESTING.md: Comprehensive manual hardware testing documentation
  - CAN and Ethernet mode setup instructions
  - Virtual CAN configuration for local testing
  - Troubleshooting guides for common issues

## [1.6.0] - 2025-01-25

### Changed

- **Repository migrated to EdgeFirstAI organization**: https://github.com/EdgeFirstAI/radarpub
- **Updated dependencies to match EdgeFirst samples**:
  - zenoh v1.6.2 → v1.3.4 (API compatibility with samples)
  - rerun v0.23.1 → v0.27.2 (with "clap" feature)
  - edgefirst-schemas v1.4.1 → v1.4.0
  - tokio v1.48.0 → v1.45.0
  - clap v4.5.53 → v4.5.52
- **Fixed zenoh API usage**: Config::default() + insert_json5(), recv_async() loops, payload().to_bytes()
- **Fixed rerun API deprecations**: Scalars archetype, removed set_time_seconds, connect_grpc_opts signature
- **Fixed RadarCube schema**: Updated to use shape/cube fields instead of width/height/data
- **Complete API documentation**: 100% rustdoc coverage for all public APIs
- **ARCHITECTURE.md rewritten**: Factual, concise documentation with mermaid packet diagrams
- Zero clippy warnings across all targets and features

### Added

- Comprehensive rustdoc documentation for all modules:
  - src/can.rs: CAN protocol and DRVEGRD UATv4 implementation
  - src/eth.rs: Ethernet/UDP SMS protocol for radar cube data
  - src/common.rs: Process priority and socket utilities
  - src/net.rs: Network UDP receiver functions
  - src/clustering/: DBSCAN clustering and ByteTrack tracking
- Mermaid packet format diagrams in ARCHITECTURE.md:
  - CAN Header Frame and Target Frame structures
  - SMS Transport Header, Debug Header, Port Header
  - Cube Header and Bin Properties structures

- **Examples directory**: Reorganized visualization examples
  - `radar_viewer` - Direct radar sensor visualization with Rerun
  - `zenoh_viewer` - Subscribe to Zenoh topics and visualize with Rerun
  - `examples/README.md` - Comprehensive example documentation
- **Library API**: Created `lib.rs` to expose modules for examples and external use
- **Open source readiness**:
  - `.github/PULL_REQUEST_TEMPLATE.md` - PR checklist for contributors
  - CODE_OF_CONDUCT.md reporting mechanism (conduct@au-zone.com)
- Open source migration: README, CONTRIBUTING, ARCHITECTURE, AGENTS documentation
- CODE_OF_CONDUCT.md (Contributor Covenant 3.0)
- SECURITY.md (security policy and vulnerability reporting)
- NOTICE.md (third-party attributions)
- Apache-2.0 license headers in all source files
- Comprehensive Mermaid diagrams for architecture visualization

### Removed

- **`drvegrd-rerun` binary**: Replaced with `radar_viewer` and `zenoh_viewer` examples
- `src/rerun.rs`: Functionality split into examples directory

### Fixed

- Markdown linting errors in documentation
- Corrected dual-channel architecture representation (CAN + UDP separate)
- Fixed all API examples to match actual function signatures

## [1.5.3] - 2025-11-22

### Fixed

- RadarCube scales array now matches published dimensions instead of raw SMS module scales

## [1.5.2] - 2024-11-XX

### Changed

- Updated Rerun dependency and API for new version

## [1.5.1] - 2024-11-XX

### Changed

- Updated dependencies to latest versions

## [1.5.0] - 2024-11-XX

### Changed

- Migrated to Zenoh 1.2

### Added

- Rust target-specific settings moved to .cargo/config.toml
- Memory profiling when profiling feature enabled
- Tracing instrumentation integrated

### Fixed

- CAN DRVEGRD messages now always treated as little endian
- Clippy warnings resolved

[Unreleased]: https://github.com/EdgeFirstAI/radarpub/compare/v1.9.0...HEAD
[1.9.0]: https://github.com/EdgeFirstAI/radarpub/compare/v1.8.0...v1.9.0
[1.8.0]: https://github.com/EdgeFirstAI/radarpub/compare/v1.7.2...v1.8.0
[1.7.2]: https://github.com/EdgeFirstAI/radarpub/compare/v1.7.1...v1.7.2
[1.7.1]: https://github.com/EdgeFirstAI/radarpub/compare/v1.7.0...v1.7.1
[1.7.0]: https://github.com/EdgeFirstAI/radarpub/compare/v1.6.3...v1.7.0
[1.6.3]: https://github.com/EdgeFirstAI/radarpub/compare/v1.6.2...v1.6.3
[1.6.2]: https://github.com/EdgeFirstAI/radarpub/compare/v1.6.1...v1.6.2
[1.6.1]: https://github.com/EdgeFirstAI/radarpub/compare/v1.6.0...v1.6.1
[1.6.0]: https://github.com/EdgeFirstAI/radarpub/releases/tag/v1.6.0
[1.5.3]: https://github.com/EdgeFirstAI/radarpub/compare/v1.5.2...v1.5.3
[1.5.2]: https://github.com/EdgeFirstAI/radarpub/compare/v1.5.1...v1.5.2
[1.5.1]: https://github.com/au-zone/radarpub/compare/v1.5.0...v1.5.1
[1.5.0]: https://github.com/au-zone/radarpub/releases/tag/v1.5.0
