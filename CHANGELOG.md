# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `--allow-command-topics` (env `ALLOW_COMMAND_TOPICS`) publishes the named topics that command the robot and logs a warning.
- A hostname in front of the recorded topic names is removed when the recording's `recording_host` metadata record names it as the topic prefix, so that the topics are published under the hostname of the system that runs replay.
- `--recorded-hostname` (env `RECORDED_HOSTNAME`) names the hostname to remove from recordings without a usable record, and is ignored for the others. A warning is logged when the topics of a recording without the record may start with a hostname. The option alone does not release a command topic, and replay stops when removing a hostname would give two topics the same name.
- `--restamp` (env `RESTAMP`) shifts message stamps and sample timestamps by one fixed amount per loop, so that the recording starts at the current time.
- Samples carry the recorded `publish_time` as their Zenoh timestamp.
- `clock_step` records are honoured, and other pauses longer than 60 s and than ten typical intervals of the topic are shortened to one interval.
- `--system` covers the costmap, planner, controller and odometry services, and both the short and the `edgefirst-` unit names of every service.
- Files without a summary or an end, for example after a power loss, can be replayed.

### Changed

- **Breaking:** `cmd_vel`, `safety_stop`, `estop`, `controller/stop`, `controller/mode`, `controller/cmd`, `follow/enable`, `follow/cmd`, `planner/goal_pose`, `planner/goal`, `robot/cmd_vel`, `robot/safety_stop` and `robot/estop` are not published unless `--allow-command-topics` names them. Only these exact names are held back.
- **Breaking:** The Zenoh session is opened in the hostname namespace, and topics are published under their recorded name without the leading `/` instead of under `rt/`.
- **Breaking:** `--dma-topic` defaults to `camera/frame`. `--topics`, `--ignore-topics`, `--dma-topic` and `--camera-image-topic` take names without the `rt/` prefix, with an optional leading `/`.
- **Breaking:** `--system` exits with status 1 before anything is published when a service cannot be stopped, instead of logging a warning and going on.
- **Breaking:** Replay exits with status 1 when the file cannot be replayed, or when no message was selected to publish, instead of exiting with status 0 or starting over without end.
- `CameraFrame` tensor `storage_kind` and `dtype` are taken from the HAL vocabulary (`TensorMemory::DmaBuf.code()`, `DType::U8.code()`) instead of literal numbers, and `format` is the HAL wire name from `PixelFormat::as_str()`. The values on the wire are unchanged (`2`, `0`, `"NV12"`/`"YUYV"`) (EDGEAI-2196).
- Added a direct dependency on `edgefirst-tensor` 0.34.1 (`static` feature only) for the shared tensor vocabulary (EDGEAI-2196).
- **Breaking:** Minimum supported Rust version is now 1.94, declared as `rust-version` in `Cargo.toml` (EDGEAI-2196).
- One H.264 decoder is opened before the first loop starts and used for the whole run, instead of one opened during each loop.
- Decoded pictures are published from the first key frame of each loop on. The recorded video is published in full.
- When the H.264 decoder cannot be opened or fails, one error is logged per loop instead of one per video message, the rest of the loop is published without pictures, and a new decoder is opened before the next loop.
- Pictures decoded from H.264 are published at the playback time of their stamp instead of after the video message that made the decoder return them.
- Pictures decoded from H.264 are published under four file descriptors in turn, and the buffer of a picture is not written to until three more are published. With the Hantro library it is three descriptors and two pictures. When the decoder needs more buffers, a warning is logged and fewer are used.
- A warning is logged when `--restamp` is used with a recording that has a clock step or a pause that is shortened.
- A warning is logged for each loop in which the H.264 video has no key frame that can be recognised.

### Fixed

- Replay finds the H.264 decoder by reading device capabilities and formats only, and names it to libvideostream in `VSL_V4L2_DECODER_DEV` unless it is already set. A device that cannot be opened is reported and tried again before the next loop, and Hantro is used only when there is no such device or `VSL_CODEC_BACKEND` is `hantro`. Buffers are no longer requested on camera devices.
- In a recording without lost pictures, pictures decoded from H.264 carry the stamp of their own video message instead of that of a later one that made the decoder return them.
- Messages are no longer sent late at the start of each loop while the H.264 decoder is opened.
- Environment variables that are set but empty, such as `CONNECT=""` and `LISTEN=""` in `replay.default`, are treated as not set instead of stopping replay at startup.
- A message logged before the first one no longer stalls the replay.
- Messages written to the file late are sent when they are due instead of in a burst. Up to 64 MiB of messages are held to put them in order.
- Messages are sent with the encoding recorded on their channel instead of always `application/cdr`.
- The recorder's `/clock_step` topic is not published.
- A recorded topic whose name is not a valid Zenoh key is skipped with a warning.

## [3.0.0] - 2026-09-15

### Changed

- **Breaking:** Bumped `edgefirst-schemas` 3.4.0 → 4.0. Synthesized camera
  frames are now `edgefirst_msgs/msg/CameraFrame` on `rt/camera/frame`
  (default `--dma-topic`), matching the live camera 4.x wire contract.
  Recorded `DmaBuffer` and `CameraFrame` messages are still skipped because
  their fds are process-local. Consumers of `rt/camera/dma` / `DmaBuffer`
  must subscribe to `CameraFrame` instead; `--camera-image-topic` is
  unchanged.
- Aligned Tracy with other EdgeFirst services: `tracing-tracy` 0.12.0,
  `tracy-client` 0.19.0, `tracy-client-sys` 0.30.0.
- Upgraded `videostream` 2.5.2 → 2.5.3.

## [2.3.0] - 2026-05-22

### Changed

- **Breaking:** `rt/camera/dma` now publishes the decoder-native NV12 buffer,
  matching the live camera wire contract. Replay no longer performs NV12→RGBA
  conversion before publishing this topic. Downstream consumers that were
  reading RGBA from `rt/camera/dma` should switch to `--camera-image-topic`
  (sensor_msgs/Image, rgba8).
- Bumped `edgefirst-schemas` 1.3.1 → 3.4.0 and adopted its zero-copy
  view/builder API (`FoxgloveCompressedVideo::from_cdr`,
  `CompressedImage::from_cdr`, `Image::builder().encode_into_vec(..)`,
  `DmaBuffer::new(..).into_cdr()`).
- Upgraded `videostream` to 2.5.2. Switched the h264 decoder construction
  from the legacy `Decoder::create(H264, fps)` to
  `Decoder::create_ex(H264, fps, CodecBackend::Auto)`; the legacy entrypoint
  bypasses the v4l2 device enumeration the 2.5.x backend relies on, while
  the `_ex` entry uses it. On imx8mp this routes to `/dev/video1 vsi_v4l2dec`
  with a tighter natural NV12 stride (1920 bytes vs the Hantro path's 2880).
- `decode_h264_msg` retries on transient decoder backpressure (V4L2 m2m OUTPUT
  queue full): up to 20 attempts, 5 ms sleep between, retrying the same data.
  Mirrors `~/Software/EdgeFirst/camera/src/replay.rs`. Without this, the very
  first decode_frame call on a cold pool returns `Io("Decoder Error")` from
  the C library and is otherwise treated as fatal.
- `main` is now sync (no `#[tokio::main]`, no `tokio::time::sleep`, no
  `tokio::process::Command`). The edgefirst-hal 0.23.1 GL backend calls
  `tokio::sync::oneshot::Receiver::blocking_recv` during converter init,
  which panics inside a tokio runtime; making `main` sync sidesteps the
  collision. Service-handler invocations use `std::process::Command` and
  the inter-frame timing loop uses `std::thread::sleep`.

### Removed

- NXP G2D (`g2d-sys`), `turbojpeg`, `dma-heap`, `tokio`, and the per-frame
  `cdr` crate dependency. All image conversion, JPEG decoding, and CMA
  allocation now go through `edgefirst-hal` 0.23.1.
- `src/image.rs` (G2D surface helpers, CMA-heap `Image`, `MappedImage`).

### Added

- `--camera-image-topic` (env `CAMERA_IMAGE_TOPIC`) and `--camera-image-buffers`
  (env `CAMERA_IMAGE_BUFFERS`, default 4) — opt-in `sensor_msgs/Image` RGBA
  publisher for consumers that need a non-dma-buf-aware decoded image stream.
  Backed by `edgefirst-hal` `ImageProcessor` (auto-selects G2D / OpenGL / CPU).
  Source tensors cached by dma-buf inode; destination tensors pre-allocated
  once and reused.
- JPEG MCAP playback now uses the optimized `edgefirst-codec` JPEG decoder
  (`peek_info` + `ImageLoad::load_image`), writing directly into pre-allocated
  NV12 dma-buf tensors — no host-side intermediate, no memcpy.

## [2.2.0] - 2026-02-26

### Changed

- Renamed environment variables to short explicit names (MCAP, REPLAY_SPEED, TOPICS, etc.)
- Upload release binaries directly instead of zipping

### Added

- Complete `replay.default` configuration file for systemd EnvironmentFile usage
- `replay.default` published as a release artifact with install instructions

## [2.1.0] - 2026-02-16

### Changed

- Migrated from vendored g2d-sys 2.0.0 to upstream g2d-sys 1.2.0
- Release workflow uses wait-on-check pattern for cross-workflow artifact downloads
- Simplified rustfmt.toml to stable-only options (removed nightly requirements)
- Replaced per-frame mmap/munmap with persistent MappedImage mappings
- Used tokio::process::Command instead of std::process::Command in async context

### Added

- AI assistant development guidelines (.github/copilot-instructions.md)
- CI and EdgeFirst badges to README
- Cache coherency documentation in ARCHITECTURE.md
- Verify Builds sentinel job in build.yml for release coordination

### Removed

- Vendored g2d-sys sub-crate (replaced by upstream crate)
- Dead code: `Image::fd()` and `MappedImage::as_slice()` methods
- dma-buf dependency (no longer needed with upstream g2d-sys)

### Fixed

- CDR serialize error handling (replaced unwrap with match)
- munmap error check (changed `> 0` to `!= 0`)
- Tracy client handle lifetime (stored in variable to prevent premature drop)
- SBOM artifact naming in release workflow (handles *.cdx.json from cargo-cyclonedx)

## [2.0.0] - 2026-01-05

### Changed

- Migrated repository from Bitbucket to GitHub (EdgeFirstAI/replay)
- Changed license from proprietary EULA to Apache-2.0
- Upgraded videostream from 0.9.1 to 2.1.4 (V4L2 CODEC API support)
- Upgraded dma-buf from 0.4.0 to 0.5.0
- Updated g2d-sys license from AGPL-3.0 to Apache-2.0
- Renamed project from "Maivin Replay" to "EdgeFirst Replay"

### Added

- GitHub Actions CI/CD workflows (test, build, sbom, release)
- SBOM generation in CycloneDX format
- Comprehensive documentation (README, ARCHITECTURE, SECURITY, CONTRIBUTING)
- SPS v2.3 compliance
- SPDX license headers in all source files

## [1.2.2]

### Changed

- Changed image dimensions to use u32 instead of i32
- Updated dependencies
- Removed incorrect comments in g2d-sys

### Added

- Memory-mapped image support

## [1.2.1]

### Added

- System mode for replay service (`--system` flag)
- Looping mode flag (`--one-shot` to disable)
- Cargo config.toml for cross-linker configuration

### Changed

- Updated Bitbucket Pipelines and dependencies

## [1.2.0]

### Changed

- Ported to Zenoh 1.2
- Renamed setup.rs to args.rs
- Enabled SBOM generation with CycloneDX in CI/CD
- Updated dependencies with clippy and formatting fixes

### Added

- Tracing instrumentation

## [1.1.3]

### Fixed

- Unrecognized topics no longer refer to any service

### Added

- Lidar topic mapping to lidarpub service

## [1.1.2]

### Added

- Wildcard and keyexpr symbol support for topic selection
- Environment variable support for MCAP and replay speed arguments
- Handling for empty TOPICS="" case

### Fixed

- Cargo clippy warnings

## [1.1.1]

### Fixed

- Radar topic not mapping to radarpub service
- Disabled sonar audit until fixed

### Changed

- Updated to Rust 1.84.0

## [1.1.0]

### Added

- System service stopping when replaying (`--system` flag)
- Warning messages when errors occur stopping services

### Changed

- Updated dependency versions
- Each service only stopped once

## [1.0.1]

### Fixed

- `--list` flag not working
- Removed empty topic handling

## [1.0.0]

### Added

- Initial release
- MCAP file replay functionality
- H.264 and JPEG video decoding
- Zenoh pub/sub integration
- G2D hardware acceleration
- DMA buffer support
- Topic filtering
- Replay speed control
- Tracy profiler integration
