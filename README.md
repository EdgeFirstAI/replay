# EdgeFirst Replay

[![Build](https://github.com/EdgeFirstAI/replay/actions/workflows/build.yml/badge.svg)](https://github.com/EdgeFirstAI/replay/actions/workflows/build.yml)
[![Test](https://github.com/EdgeFirstAI/replay/actions/workflows/test.yml/badge.svg)](https://github.com/EdgeFirstAI/replay/actions/workflows/test.yml)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![EdgeFirst](https://img.shields.io/badge/EdgeFirst-Perception-green)](https://doc.edgefirst.ai)

MCAP replay utility for EdgeFirst edge AI platforms. Replays recorded sensor
data through Zenoh messaging for development, testing, and demonstration.

## Features

- MCAP file playback with timing preservation, including across steps of the recorder's clock
- Recorded publish times and encodings kept on every sample, or shifted to the current time with `--restamp`
- Topics that command the robot under their default names are held back unless they are released
- H.264 and JPEG video decoding via hardware VPU
- DMA buffer sharing for zero-copy video pipelines
- Zenoh pub/sub integration for message distribution
- Topic filtering (include/exclude patterns)
- Configurable replay speed
- System service control (can stop the sensor, perception and navigation services that publish the replayed topics)
- Tracy profiler integration for performance analysis

## Requirements

- Linux (aarch64 or x86_64)
- G2D library (libg2d.so.2) for hardware-accelerated graphics
- DMA-Heap support for buffer allocation
- Rust 1.94 or later (for building from source)

## Installation

### From Source

```bash
# Clone the repository
git clone https://github.com/EdgeFirstAI/replay.git
cd replay

# Build release binary
cargo build --release

# Binary will be at target/release/edgefirst-replay
```

### Cross-compilation for ARM64

```bash
cargo build --release --target aarch64-unknown-linux-gnu
```

## Usage

```bash
edgefirst-replay <MCAP_FILE> [OPTIONS]
```

### Examples

```bash
# Basic replay at normal speed
edgefirst-replay recording.mcap

# Replay at 2x speed
edgefirst-replay recording.mcap --replay-speed 2.0

# List all topics in the recording
edgefirst-replay recording.mcap --list

# Replay only camera topics
edgefirst-replay recording.mcap --topics "camera/**"

# Replay everything except what fusion publishes, to test a running fusion service
edgefirst-replay recording.mcap --ignore-topics "fusion/**"

# Replay with message stamps that start at the current time
edgefirst-replay recording.mcap --restamp

# Replay once without looping
edgefirst-replay recording.mcap --one-shot

# Stop conflicting system services before replay
edgefirst-replay recording.mcap --system
```

### Options

| Option | Description | Default |
|--------|-------------|---------|
| `-r, --replay-speed` | Playback speed multiplier | `1.0` |
| `-l, --list` | List topics in MCAP file | - |
| `-o, --one-shot` | Play once without looping | - |
| `-s, --system` | Stop the services that publish the replayed topics | - |
| `-t, --topics` | Topics to publish (space-separated) | All topics |
| `-i, --ignore-topics` | Topics to ignore (space-separated) | - |
| `--allow-command-topics` | Topics that command the robot to publish as well (space-separated) | - |
| `--recorded-hostname` | Hostname to remove from the start of the recorded topic names | From the recording |
| `--restamp` | Shift message stamps and sample timestamps to start at the current time | - |
| `--dma-topic` | Synthesized CameraFrame topic | `camera/frame` |
| `--camera-image-topic` | Decoded RGBA image topic, for example `camera/image` | Disabled |
| `--camera-image-buffers` | Buffers allocated for the RGBA images | `4` |
| `--rust-log` | Application log level | `info` |
| `--tracy` | Enable Tracy profiler broadcast | - |
| `--mode` | Zenoh connection mode | `peer` |
| `--connect` | Zenoh endpoints to connect to | - |
| `--listen` | Zenoh endpoints to listen on | - |
| `--no-multicast-scouting` | Disable Zenoh multicast discovery | - |

### Environment Variables

These options can also be set through environment variables. [replay.default](replay.default) describes the settings of the systemd service. A variable that is set but empty counts as not set:

- `MCAP` - Path to MCAP file
- `REPLAY_SPEED` - Playback speed
- `TOPICS` - Topics to publish (space-separated)
- `IGNORE_TOPICS` - Topics to ignore (space-separated)
- `ALLOW_COMMAND_TOPICS` - Topics that command the robot to publish as well (space-separated)
- `RECORDED_HOSTNAME` - Hostname to remove from the start of the recorded topic names
- `RESTAMP` - Shift stamps to the current time (`true` or `false`)
- `CAMERA_IMAGE_TOPIC` - Decoded RGBA image topic
- `RUST_LOG` - Log level
- `TRACY` - Enable Tracy profiler
- `VSL_V4L2_DECODER_DEV` - V4L2 device that decodes H.264, for example `/dev/video1`. Found automatically when not set
- `VSL_CODEC_BACKEND` - Set to `hantro` to decode H.264 with the Hantro library instead of a V4L2 device

### Video decoding

When the replayed topics include H.264 video, replay publishes the decoded pictures on `--dma-topic` as well as the recorded video. The decoder is opened before the first loop starts and is used for the whole run. When it cannot be opened or fails, replay logs an error, publishes everything except the pictures for the rest of that loop, and tries to open one again before the next loop starts. A decoder that failed, or that returned nothing for more pictures than it can hold, is replaced before the next loop starts; one that stops later in a loop than that is replaced one loop later. Every attempt uses the device chosen when replay started, and no other decoder.

Replay uses the device named by `VSL_V4L2_DECODER_DEV`. A name that is not an H.264 decoder gives an error in each loop and no pictures. When it is not set, replay looks through `/dev/video*` for a memory-to-memory device that accepts H.264. It only reads the capabilities of each device, and the formats of memory-to-memory devices. Devices that report that they are not ready are tried again for up to two seconds. When there is no such device, replay uses the Hantro library. The choice is made once, when replay starts: restart replay when the device appears later.

A recording often starts between two key frames. Each loop publishes the recorded video in full, and the pictures from the first key frame on. Pictures still in the decoder when a loop ends are dropped. When damaged video makes the decoder lose pictures, the same number is missing at the start of each later loop. The decoder is replaced between two loops when that number would exceed 12 with a V4L2 device, or 19 with the Hantro library.

The video must be an Annex B stream, where each NAL unit follows a start code. A key frame is recognised by an IDR slice or a sequence parameter set. Streams with length-prefixed NAL units, and streams that are only refreshed gradually without either of these, are published without pictures, and a warning is logged at the end of each loop.

No video device is opened when the replayed topics hold no H.264 video, or with `--list`.

Pictures are decoded ahead of time. Each is published at the playback time of its stamp, before its video message. A picture whose stamp is more than two seconds older than the log time of its message is published two seconds before the message. One whose stamp is newer than that log time, or more than ten seconds older, is published together with its message. Before a loop starts, video from its first two seconds is decoded until the first picture is ready, and the loop starts with that picture when it is due before the first message. When the video pauses for more than two seconds, the pictures that are still in the decoder come out late, near the end of the pause.

Published pictures use four file descriptors in turn, and the buffer of a picture is not written to until three more pictures are published. With the Hantro library it is three descriptors and two more pictures. The exceptions are:

- When the decoder stops because it needs more buffers, it gets the oldest ones back. From then on fewer pictures stay intact, at least one, under one descriptor more than that, and replay logs a warning. A running model still counts the earlier descriptors until it has received 64 more pictures, which takes about two seconds at 30 FPS and four at 15 FPS. In that time a model that falls behind can read a picture that is already being overwritten: at 30 FPS it takes pictures to be intact for 92 ms after their stamp when it counted four descriptors, but they are for only 67 ms with two pictures kept, and 33 ms with one.
- When damaged video makes the decoder lose three or more pictures in a row, it gets the oldest buffers back as well. If the pictures resume without a key frame, replay cannot tell this from a decoder that needs more buffers: it logs the same warning, and fewer pictures stay intact for the rest of the run.
- When the stamp of a picture is earlier than the one before it, the pictures before it stay intact for a shorter time than the gaps between their stamps suggest.

### Running a model on a recording

A running model service can process the pictures of a recording, for example to compare models on the same drive. Start the model service with the model to test, then replay without the recorded results of the model:

```bash
sudo systemctl start model
sudo edgefirst-replay recording.mcap --system --restamp --ignore-topics "model/**"
```

- `--restamp` is required. The model skips pictures whose stamps are too old.
- `--ignore-topics "model/**"` leaves out the recorded results, so that only the running model publishes them.
- `--system` stops the camera service, which would publish on `camera/frame` as well, and the services that publish the other replayed topics. It does not stop the model service, because its topics are ignored. It does not start it either.
- Start the model before replay: its unit starts the camera service as well, which `--system` then stops. To change the model during a replay, restart it with `sudo systemctl restart --job-mode=ignore-dependencies model`, which leaves the camera service stopped.
- Keep the default `--replay-speed`. At speeds above 1 the stamps run ahead of the current time, so the model skips nothing, and pictures can be overwritten while it reads them. At speeds below 1 the stamps fall behind, and the model skips the pictures.
- A clock step in the recording ends this for the rest of the loop. After a step back, the model skips every picture. After a step forward or a pause that is shortened, the stamps are ahead of the current time, and the model no longer skips pictures that are too old: when it is slow, it can read a picture that was overwritten. Replay logs a warning when it starts.
- The recorded results of other services were made with the recorded model. To run fusion on the new results, start it before replay as well and use `--ignore-topics "model/** fusion/**"`.
- The recording needs H.264 video, with stamps from the same clock as its log times.
- Replay must decode with a V4L2 device. With the Hantro library, which is used when there is no such device or `VSL_CODEC_BACKEND` is `hantro`, the pictures are published with a row length of 1.5 times the true one. The model then receives distorted pictures and finds nothing in them, and no warning is logged.

### Topic names

Replay joins Zenoh in a namespace named after the host, like the other EdgeFirst services, and publishes each recorded topic without its leading `/`: `/camera/h264` is published as `camera/h264`, which is `<hostname>/camera/h264` on the wire. `--topics`, `--ignore-topics`, `--dma-topic` and `--camera-image-topic` take the same names, with or without the leading `/`. Filters are Zenoh key expressions, so `camera/**` matches every camera topic.

### Recordings with a hostname in the topic names

Some recordings store topics with the hostname of the system that made them, such as `/<host>/camera/h264`. Replay publishes them under the hostname of the system it runs on instead, when it knows which name to remove:

| The recording has | What replay does |
|---|---|
| A `recording_host` metadata record without a topic prefix | Publishes the topics as stored |
| A `recording_host` metadata record with a topic prefix | Removes that prefix, and logs from how many topics |
| No such record, and all topics start with the same name, which no known topic starts with | Publishes the topics as stored, and logs a warning |
| No such record, and ordinary topics | Publishes the topics as stored |

Replay does not guess a hostname. When the warning appears and the name in it is a hostname, remove it with `--recorded-hostname`:

```bash
edgefirst-replay drive.mcap --recorded-hostname verdin-imx8mp-12345678
```

- The name is compared exactly, including upper and lower case. Topics that do not start with it are published as stored.
- The option is for recordings without a usable record. When the recording has one, the option is ignored and a warning is logged.
- When two topics would get the same name, for example `/controller/status` and `/status` with `--recorded-hostname controller`, the name is not a hostname. Replay and `--list` stop with status 1 and name both topics.
- The hostname is removed first. The topic filters and `--system` use the name without it, and `--list` prints it that way.
- A topic that commands the robot is held back by its recorded name as well as by its name without the hostname. Removing a hostname alone therefore never releases a command: with `--recorded-hostname controller`, `/controller/stop` is held back although it would be published as `stop`.
- `--allow-command-topics` takes the name a topic is published under. Once the hostname is removed, `cmd_vel` releases `/<host>/cmd_vel`. This is also true for a name that is not a hostname: `--recorded-hostname robot --allow-command-topics cmd_vel` publishes `/robot/cmd_vel` as `cmd_vel`.
- A topic that is held back only because of its recorded name, such as `/controller/stop` above, cannot be released while the hostname is removed. If the name came from `--recorded-hostname`, correct it or leave it out. If it came from the `recording_host` record, the topic cannot be released, because the option is ignored for such a recording.
- Until the hostname is removed, `/<host>/cmd_vel` is not held back. It is published as `<hostname>/<host>/cmd_vel`. The warning says how many topics would be held back.
- A record that is damaged or malformed, or several that differ, stop replay and `--list` with status 1, unless the option is given. A file that was cut off, for example by a power loss, is replayed as far as it goes.

### Topics that command the robot

> [!WARNING]
> A recording of a drive can contain the commands that drove the robot. Publishing them on a unit that is connected to a robot can move it or release a stop.

> [!WARNING]
> Only the exact names below are held back. A recording from a robot whose command topics were renamed is not covered: with `COMMAND_TOPIC=base/cmd_vel` in the controller's settings, or a topic prefix on the robot bridge, the recorded commands are published by default.

List the topics of a recording before replaying it, and name every other topic that commands the robot in `--ignore-topics`:

```bash
edgefirst-replay recording.mcap --list
edgefirst-replay recording.mcap --ignore-topics "base/cmd_vel base/safety_stop"
```

Replay does not publish control and command messages by default. Every topic known to command or control the robot belongs on the list below, and new ones are added as they are found.

These topics are not published by default, even when `--topics` matches them:

| Topic | Effect |
|-------|--------|
| `cmd_vel` | Velocity command for the robot |
| `safety_stop` | Holds or releases the safety stop |
| `estop` | Emergency stop |
| `controller/stop` | Holds or releases the operator's stop |
| `controller/mode` | Switches the controller between preview and drive |
| `controller/cmd` | Velocity command with a stamp, as the controller sent it |
| `follow/enable` | Starts or stops following a person |
| `follow/cmd` | Velocity command with a stamp, as the follow script sent it |
| `planner/goal_pose` | Goal the robot drives to |
| `planner/goal` | Goal the planner holds, which the controller pairs with the path it drives |
| `robot/cmd_vel` | Velocity command for a robot bridge with prefixed topics |
| `robot/safety_stop` | Safety stop for a robot bridge with prefixed topics |
| `robot/estop` | Emergency stop for a robot bridge with prefixed topics |

`--allow-command-topics` publishes the ones it names, and logs a warning. It takes exact names only:

```bash
edgefirst-replay recording.mcap --allow-command-topics "planner/goal_pose"
```

With the default options the goal marker of a replayed drive is not shown, because `planner/goal` is held back.

Holding these topics back does not stop a running controller from acting on the other replayed topics. Replay a drive only on a unit that is off the robot or with the robot bridge stopped.

### Timing

Recorded messages are sent in the order of their log times, with the gaps they were recorded with, divided by `--replay-speed`. Recorders can write a message after others that were logged later, so replay reads ahead and holds up to 64 MiB of messages to put them in order. When that is not enough, a message that is found too late is sent at once. Up to 64 MiB more are held to decode video ahead of time. The messages of one topic are always sent in the order they were written.

Pictures decoded from H.264 are sent at the playback time of their stamp, but at most two seconds before their video message. When the stamps of a recording are two to ten seconds behind its log times throughout, every picture is therefore sent two seconds before its video message and the other messages logged with it.

Steps of the recorder's clock that are described by `clock_step` records are taken out. Any other pause is shortened to one typical interval of the topic that ends it when it is longer than 60 s and also longer than ten of these intervals, where the typical interval is the median gap between the messages of that topic. Every pause of up to 60 s plays as recorded, also when it is a step of the clock without a `clock_step` record.

This also shortens real pauses of more than 60 s when the median gap of the topic that ends them is far below its period: a topic sent in bursts, a topic with two publishers, or a recording that holds only a topic with irregular gaps. Such a recording plays in less time than it covers.

A step back of the clock without a `clock_step` record is not detected: the messages after it are sent at once until the log time catches up.

Where possible, wait for the clock to be synchronized before starting a recording, so that the recording has no clock step in it. This is not always possible.

Samples are sent with Zenoh's default congestion control, which drops them when a subscriber or the network cannot keep up. The `/clock_step` topic is not published.

Each sample carries the recorded publish time as its Zenoh timestamp, or the log time when no publish time was recorded, so recording a replay keeps the original acquisition times.

With `--restamp`, the stamps in the CDR messages and every sample timestamp are shifted by one amount, which makes the first published message or picture current and keeps the gaps between stamps. Clock steps and shortened pauses change when messages are sent, not the amount: after a step of an hour forward, stamps are an hour ahead of the current time for the rest of the loop, and after a step back they are an hour behind it. Each loop uses a new amount. With a `--replay-speed` other than 1, stamps drift from the current time as the loop goes on, because their gaps are not scaled.

What `--restamp` shifts in a message:

- Shifted: every `builtin_interfaces/Time` field in the definition recorded with the topic, at any depth. That is the stamp in each header, and also fields such as `reset_stamp`, `map_stamp` and `map_load_time`.
- Not shifted: times that are zero, `builtin_interfaces/Duration` fields, `time` in `edgefirst_msgs/LocalTime`, `time_ref` in `sensor_msgs/TimeReference`, and `input_timestamp`, `model_time` and `output_time` in `edgefirst_msgs/Detect`, which hold a duration, an offset or the time of another clock.
- JSON messages are not changed.
- A message whose definition is missing or cannot be read, or that does not fit its definition, is published with its recorded times. A warning is logged once for the schema or the topic.

### Exit status

Replay exits with status 1 when the file cannot be opened or read, when its `recording_host` record cannot be used, when removing the recorded hostname would give two topics the same name, when `--system` cannot stop a service, and when no message was selected to publish, for example because the file has only topics that are ignored or held back.

### System services

`--system` stops the services that publish the replayed topics before the replay starts: camera, radarpub, imu, navsat, lidarpub, fusion, model, costmap, planner, controller, odometry and local_time. Both unit names are covered, for example `camera` and `edgefirst-camera`. Topics that are ignored or held back do not stop a service. Units that are not installed or not running are skipped. If a unit cannot be stopped, for example without root privileges, replay logs an error that names it and exits with status 1 before publishing anything; units stopped until then stay stopped. A program that starts replay as a systemd service has to check that the service is still running afterwards, because the start itself succeeds. The services are not started again afterwards. The robot bridge is not stopped.

## Architecture

See [ARCHITECTURE.md](ARCHITECTURE.md) for system design details.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for development guidelines.

## License

Apache-2.0 - See [LICENSE](LICENSE) for details.

## Security

See [SECURITY.md](SECURITY.md) for vulnerability reporting.
