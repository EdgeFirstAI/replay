# Architecture

## Overview

EdgeFirst Replay is a Rust application that replays MCAP recordings through
the Zenoh messaging system, with special handling for video streams using
hardware-accelerated decoding and DMA buffer sharing.

## Component Diagram

```
+----------------+     +------------------+     +----------------+
|   MCAP File    | --> |  Message Stream  | --> |    Zenoh       |
|   (mcap crate) |     |    Processing    |     |   Publisher    |
+----------------+     +------------------+     +----------------+
                              |
                              v
                    +------------------+
                    |  Video Pipeline  |
                    +------------------+
                    |  H.264 (V4L2)    |
                    |  JPEG (hal codec)|
                    +--------+---------+
                             |
                    +--------v---------+
                    |  CameraFrame     |
                    |  (NV12 dma-buf)  |
                    +--------+---------+
                             |
                    +--------v---------+
                    |  Optional RGBA   |
                    |  (hal ImageProc) |
                    +------------------+
```

## Modules

### main.rs

Entry point and core replay logic:

- MCAP file memory-mapping and parsing
- The replay loop: waiting for each message, shifting its times and publishing it
- Decoding ahead: the next video message is decoded as soon as a picture was published, and the picture that comes out is held until the playback time of its stamp. A picture is due at most two seconds before its message, and with the message when its stamp is newer than the log time of the message or more than ten seconds older
- The clock of a loop starts with the first picture when that is due before the first message
- While no picture is ready, each video message leads to one more decode call. So does every other message when no video was within reach before
- `CameraFrame` synthesis from decoded video
- Tracy profiler integration

### topics.rs

Topic names and selection:

- The published key of a recorded topic: its name without the leading `/` and without the recorded hostname, which is removed before the filters are applied
- Include and ignore filters
- The topics that command the robot, which are published only when released by name. A topic counts as one by its recorded name or by its name without the recorded hostname
- Exclusion of the recorder's `/clock_step` topic

### metadata.rs

Reads the MCAP Metadata records with a given name through the summary, or by a scan of the file. A damaged record is an error, and one cut off by the end of the file is left out.

### recorded_host.rs

Reads the `recording_host` Metadata record, which holds the `hostname` of the system that made the recording and the `topic_prefix` that its topics start with: empty, or `/<hostname>`. Without the record, it finds a first segment shared by all topics that no topic in `services.json` starts with. That segment is only reported in a warning.

### timeline.rs

The playback time of each message. Two readings of the log times before the first loop find the typical intervals and the long pauses, and each loop then computes the times while the file is read:

- Log times come from the message indexes, or from the messages when the indexes are missing or incomplete
- `clock_step` Metadata records are read through the summary, or by a scan of the file, and each step is subtracted from the messages logged after it
- The typical interval of a topic is the median gap between its messages, to within 1/64
- On the timeline sorted by log time, a gap longer than 60 s and than ten typical intervals of the topic that ends it is shortened to one interval
- A message logged before the previous one of its topic is due with the latest message before it in the file
- The log times of at most 16,384 messages are held at once, whatever the length of the recording. What is kept for the whole recording is one entry for each clock step, each shortened pause and each topic

### schedule.rs

Puts the messages in the order of their playback times while the file is read. A message is held while the timeline has an earlier one among the next 16,384 in the file, up to 64 MiB in total. Beyond that the earliest message held is sent without waiting.

### upcoming.rs

Reads up to two seconds of playback time, or about 64 MiB of messages, ahead of the next message to send, and yields the video messages in it early. These messages are held in addition to those in `schedule.rs`, so both together hold up to about 128 MiB.

### handles.rs

The file descriptors under which decoded H.264 pictures are published in turn, one more than the pictures that are kept from the decoder. Each is made to refer to the buffer of the next picture with `dup3`. A receiver that counts the descriptors gets the number of pictures after which a descriptor is used again, whatever the number of buffers in the decoder.

### restamp.rs

Shifts the `builtin_interfaces/Time` fields of CDR messages for `--restamp`. The fields are located by walking each message with the `ros2msg` definition recorded in the file.

### output.rs

Publishes samples with the recorded encoding and publish time.

### video_decode.rs

H.264 and JPEG decoding:

- Hardware V4L2 mem2mem decoder via videostream (`Decoder::create_ex`)
- One decoder for the whole run, opened before the clock of the first loop starts
- A decoder that fails is not used for the rest of the loop. One that could not be opened is tried again, on the same device, before the clock of the next loop starts
- A decoder that failed, or that returned nothing for more pictures than it can hold, is replaced before the next loop's clock starts; one that stops later in a loop than that is replaced one loop later
- A decoder that returns nothing for more pictures than it can hold gets no input until the next key frame. When it returns nothing after that either, it has failed
- A decoder with more pictures outstanding than it can hold, because it lost some, is used to the end of the loop and then replaced
- At the start of each loop, input that was not decoded is dropped, and nothing is decoded until a message with a sequence parameter set or an IDR slice in Annex B format. A loop without one ends with a warning
- Messages with a picture that the decoder took, and pictures it returned, are counted. Those still in the decoder when a loop ends are dropped when they come out in the next one. The decoder holds at most 12 with V4L2 (4 input and 8 picture buffers in videostream). For Hantro, whose buffers depend on the stream, 19 is an estimate: 16 reference pictures, the current one and 2 more
- A picture gets the stamp of the message as many pictures back as the decoder held when it held the fewest, not counting pictures of the previous loop. Lost pictures therefore do not shift the stamps of the ones after them. The stamp is not the picture's own in these cases. The third and fourth last until the decoder is replaced, and the second and fifth can. It may not be replaced during the run:
    - Late by the lost pictures, for a picture that was in the decoder when it lost others
    - Late by the extra pictures, while the decoder holds more than before
    - Early by the difference, up to the number lost, once the decoder holds fewer pictures after it lost some
    - Early when pictures were lost before the decoder returned its first one: by as many, and by the messages that were ignored in between. The stamp is never from more pictures back than the decoder can hold
    - Late by the other pictures, after a message with several pictures, which counts as one, while they are in the decoder. The next loop then starts with as many pictures of the previous one, which have stamps of the new loop or are dropped when it has none yet
    - That of another picture, for a picture that the decoder returns again or out of order in a damaged stretch of the video
- The buffers of the last published pictures are kept from the decoder:
    - V4L2 has eight picture buffers and three are kept, which leaves five while a picture is decoded and four once one is ready to be published
    - Hantro allocates two buffers more than the decoder asks for, and two are kept, which leaves as many as it asks for while a picture is decoded
- The decoder gets the oldest kept buffer back when it takes three messages in a row without returning a picture, and with each further one, or when it fails to take data for 100 ms. When it then returns a picture without a key frame in between, fewer are kept from then on, at least one, also by a decoder that replaces it. With a key frame in between, the number stays, unless the decoder got buffers back less than nine pictures before
- A kept buffer is not given back when the decoder has replaced its buffers, for example for another picture size. It is recognised by the inode of the buffer. The Hantro library leaves its old buffers open, so there they are given back. When the decoder is closed, it is stopped before the kept buffers are freed
- Transient OUTPUT-queue backpressure retries
- JPEG decode through `edgefirst-codec` into a pre-allocated NV12 dma-buf ring

### video_device.rs

Finds the device that decodes H.264, before any other thread is started, and names it to libvideostream in `VSL_V4L2_DECODER_DEV`:

- A device already named there is used without a search
- `VIDIOC_QUERYCAP` is sent to each `/dev/video*` device in numeric order, and `VIDIOC_ENUM_FMT` only to memory-to-memory devices. No other request is made
- While no decoder is found, the devices that answered `ENODEV` are tried again for up to two seconds
- A device is opened with the V4L2 backend, which does not fall back to Hantro. `VSL_CODEC_BACKEND=hantro` selects the Hantro backend without a search
- Without such a device, the Hantro backend is opened by name, which does not search the video devices
- There is no search when no selected topic holds H.264 video

### image_publish.rs

Optional `sensor_msgs/Image` RGBA side channel (`--camera-image-topic`):

- `edgefirst-hal` `ImageProcessor` (G2D / OpenGL / CPU)
- Inode-keyed source tensor cache and a reused destination ring

### args.rs

CLI argument parsing with Zenoh configuration:

- Clap-based argument definition
- Environment variable support
- Topic pattern parsing
- Zenoh configuration generation, with the hostname as the session namespace

### services.rs

System service control for topic conflict resolution:

- Topic to service mapping (sensor, perception and navigation services)
- Service stopping via systemctl, under the short and the `edgefirst-` unit names

#### services.json Configuration

The embedded `services.json` file maps topics to the services that publish them. A topic is looked up by its full name first and by its first segment otherwise. When replay runs with the `--system` flag, it stops the services that publish the replayed topics.

```json
{
    "camera": ["camera"],            // camera/** -> camera, edgefirst-camera
    "planner": ["planner"],          // planner/** -> planner, edgefirst-planner
    "planner/goal_pose": [],         // read by the planner, published by others
    "tf": ["costmap", "odometry"],   // published by both services
    "tf_static": []                  // static transforms, no service to stop
}
```

Topics without an entry stop no service. Units that are not installed or not running are skipped. Replay exits before publishing when a unit cannot be stopped.

## Data Flow

1. **MCAP Parsing**: File is memory-mapped and parsed using the mcap crate
2. **Topic Filtering**: Topics filtered by include/exclude patterns, with the topics that command the robot held back
3. **Video Detection**: H.264 and JPEG streams identified by topic/encoding
4. **Hardware Decoding**: H.264 via videostream V4L2; JPEG via edgefirst-codec
5. **CameraFrame Publishing**: Decoder-native NV12 dma-buf as schemas 4.0
   `CameraFrame` on `--dma-topic` (default `camera/frame`)
6. **Optional RGBA**: `--camera-image-topic` converts NV12 → `sensor_msgs/Image`
7. **Passthrough**: Recorded messages published with their recorded encoding and publish time, unchanged unless `--restamp` is given. Recorded
   `DmaBuffer` / `CameraFrame` messages are skipped (fds are process-local).

## Performance Considerations

### Zero-Copy Pipeline

The system uses DMA buffers throughout to minimize memory copies:

- MCAP file is memory-mapped (not loaded into RAM)
- Decoder outputs directly to DMA buffers
- JPEG decode writes into a pre-allocated NV12 dma-buf ring
- Zenoh publishes CameraFrame descriptors that name those fds

### Hardware Acceleration

- **VPU / V4L2**: Hardware H.264 decode (`/dev/video1 vsi_v4l2dec` on imx8mp)
- **HAL ImageProcessor**: Optional NV12 → RGBA (G2D / OpenGL / CPU)
- **edgefirst-codec**: JPEG decode into dma-buf tensors

## Cache Coherency

DMA-buf buffers allocated from the CMA heap (`linux,cma`) are CPU-cached.
After G2D writes to these buffers via DMA, consumers must follow the complete
cache coherency protocol to avoid reading stale data:

1. **DRM PRIME import** — `DRM_IOCTL_PRIME_FD_TO_HANDLE` creates a persistent
   `dma_buf_attach`. Without this, `DMA_BUF_IOCTL_SYNC` is a no-op.
2. **Persistent mmap** — map once, keep for the buffer lifetime.
3. **SYNC_START** before CPU reads — invalidates CPU caches.
4. **SYNC_END** after CPU reads — completes the access.

See the [g2d-rs ARCHITECTURE.md](https://github.com/EdgeFirstAI/g2d-rs/blob/main/ARCHITECTURE.md)
for complete details.

**Current status:** The replay service does not implement DRM PRIME import.
Consumers reading published DMA-buf fds must handle cache coherency themselves,
or the system must use `linux,cma-uncached` heaps where no cache maintenance
is required.

## Dependencies

### Runtime

- **edgefirst-hal / edgefirst-codec 0.23.1**: Image conversion and JPEG decode
- **edgefirst-schemas 4.0**: Zero-copy `CameraFrame` / compressed-video views
- **videostream 2.5.3**: V4L2 H.264 decode
- **zenoh 1.3.4**: Pub/sub messaging
- **mcap 0.18.0**: MCAP file format

### Hardware

- **V4L2 decoder** (`vsidaemon` + `/dev/video1` on imx8mp)
- **Optional G2D / GPU** via HAL for `--camera-image-topic`
