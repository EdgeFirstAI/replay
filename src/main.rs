// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! EdgeFirst MCAP replay service.

mod args;
mod handles;
mod image_publish;
mod metadata;
mod output;
mod recorded_host;
mod restamp;
mod schedule;
mod services;
#[cfg(test)]
mod testing;
mod timeline;
mod topics;
mod upcoming;
mod video_decode;
mod video_device;

use args::{scrub_empty_env, Args, KEEP};
use clap::Parser;
use edgefirst_hal::tensor::TensorDyn;
use edgefirst_schemas::{
    builtin_interfaces::Time,
    edgefirst_msgs::{CameraFrame, TensorFields, TensorPlaneView},
    foxglove_msgs::FoxgloveCompressedVideo,
    sensor_msgs::CompressedImage,
};
use edgefirst_tensor::{DType, PixelFormat, PixelLayout, TensorMemory};
use handles::Handles;
use image_publish::HalImagePublisher;
use log::{debug, error, info, warn};
use mcap::{read::Options, Channel, Message, MessageStream, Summary};
use memmap2::Mmap;
use output::Output;
use recorded_host::RecordingHost;
use restamp::Restamper;
use schedule::Schedule;
use services::ServiceHandler;
#[cfg(target_os = "linux")]
use std::os::fd::AsRawFd;
use std::os::fd::BorrowedFd;
use std::{
    collections::HashSet,
    env,
    error::Error,
    fs,
    path::Path,
    process,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread::sleep,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use timeline::Timeline;
use topics::{is_command, without_host, Selection};
use tracing::{info_span, instrument};
use tracing_subscriber::{layer::SubscriberExt as _, reload, Layer as _, Registry};
use tracy_client::{frame_mark, secondary_frame_mark};
use upcoming::{Item, Upcoming, AHEAD};
use video_decode::{most_kept, JpegStream, Origin, Picture, VideoDecoder};
use video_device::{DecoderDevice, SystemDevices};
use videostream::{decoder::CodecBackend, frame::Frame};
use zenoh::{bytes::Encoding, key_expr::OwnedKeyExpr, time::TimestampId, Session, Wait};

const SCHEMA_DMA_BUFFER: &str = "edgefirst_msgs/msg/DmaBuffer";
const SCHEMA_CAMERA_FRAME: &str = "edgefirst_msgs/msg/CameraFrame";
const SCHEMA_COMPRESSED_VIDEO: &str = "foxglove_msgs/msg/CompressedVideo";
/// Longest time from a stamp to its log time on the same clock.
const MAX_AGE: Duration = Duration::from_secs(10);
/// Environment variable with the V4L2 device that libvideostream decodes with.
const DECODER_DEVICE: &str = "VSL_V4L2_DECODER_DEV";
/// Environment variable with the backend of libvideostream.
const CODEC_BACKEND: &str = "VSL_CODEC_BACKEND";
/// HAL tensor-ABI codes carried (not interpreted) by schemas 4.0, taken
/// from the HAL vocabulary rather than written out.
const TENSOR_STORAGE_KIND_DMA_BUF: u32 = TensorMemory::DmaBuf.code();
const TENSOR_DTYPE_U8: u32 = DType::U8.code();

fn map_mcap<P: AsRef<Path>>(p: P) -> Result<Mmap, String> {
    let fd = match fs::File::open(p.as_ref()) {
        Ok(v) => v,
        Err(e) => return Err(format!("Couldn't open MCAP file: {:#?} {e}", p.as_ref())),
    };
    match unsafe { Mmap::map(&fd) } {
        Ok(v) => Ok(v),
        Err(e) => Err(format!("Couldn't map MCAP file: {e}")),
    }
}

fn get_topics(data: &[u8], summary: Option<&Summary>) -> HashSet<String> {
    if let Some(summary) = summary {
        let topics: HashSet<String> = summary.channels.values().map(|c| c.topic.clone()).collect();
        if !topics.is_empty() {
            return topics;
        }
    }
    // Didn't find topics in summary, proceed to find topics by looping
    // through all the messages
    match messages(data) {
        Ok(messages) => messages.map(|m| m.channel.topic.clone()).collect(),
        Err(e) => {
            error!("Could not parse mcap file: {:?}", e);
            HashSet::new()
        }
    }
}

/// Readable messages in file order. The end of the file may be missing.
fn messages(data: &[u8]) -> mcap::McapResult<impl Iterator<Item = Message<'static>> + '_> {
    let stream = MessageStream::new_with_options(data, Options::IgnoreEndMagic.into())?;
    Ok(stream.filter_map(|message| {
        message
            .inspect_err(|e| error!("Could not parse mcap message: {:?}", e))
            .ok()
    }))
}

/// Returns the hostname to remove from the recorded `topics` and logs what is
/// done with them.
///
/// # Errors
///
/// When the option does not name it and the recording's own record of its host
/// cannot be used, or when two topics would be published under one name.
fn hostname_to_remove(
    args: &Args,
    data: &[u8],
    summary: Option<&Summary>,
    topics: &HashSet<String>,
    services: &ServiceHandler,
) -> Result<Option<String>, String> {
    let recorded = RecordingHost::read(data, summary);
    let option = args.recorded_hostname.as_ref();
    let host = match (recorded, option) {
        (Ok(Some(recorded)), option) => {
            let hostname = recorded.hostname;
            if let Some(option) = option {
                warn!(
                    "Ignoring --recorded-hostname {option}, because the recording says that \
                     it was made on {hostname}"
                );
            }
            let Some(prefix) = recorded.prefix else {
                info!("Recorded on {hostname}, topics are stored without the hostname");
                return Ok(None);
            };
            prefix
        }
        (Ok(None), Some(option)) => option.clone(),
        (Err(e), Some(option)) => {
            warn!("Using --recorded-hostname {option}, because {e}");
            option.clone()
        }
        (Err(e), None) => return Err(e),
        (Ok(None), None) => {
            if let Some(name) = recorded_host::shared_segment(topics, |s| services.is_known(s)) {
                let commands = topics
                    .iter()
                    .filter(|t| is_command(without_host(t, Some(name)).0))
                    .count();
                warn!(
                    "The recording does not say which host made it, and all topics start with \
                     {name}, which is kept. If {name} is a hostname, remove it with \
                     --recorded-hostname {name}: {commands} of the {} topics would then be held \
                     back, because they command the robot",
                    topics.len()
                );
            }
            return Ok(None);
        }
    };
    if let Some((a, b, name)) = topics::name_clash(topics, &host) {
        return Err(format!(
            "removing the hostname {host} would publish both {a} and {b} as {name}, so it is \
             the wrong hostname for this recording"
        ));
    }
    let removed = topics
        .iter()
        .filter(|t| without_host(t, Some(&host)).1)
        .count();
    let kept = topics.len() - removed;
    let message = format!(
        "Removed the recorded hostname {host} from {removed} topics, \
         {kept} do not start with it"
    );
    if removed == 0 {
        warn!("{message}");
    } else {
        info!("{message}");
    }
    Ok(Some(host))
}

/// Selects the topics to publish. `host` is removed from the recorded names.
fn select_topics(args: &Args, recorded: HashSet<String>, host: Option<&str>) -> Selection {
    let include: Vec<OwnedKeyExpr> = args.topics.iter().flatten().cloned().collect();
    let ignore: Vec<OwnedKeyExpr> = args.ignore_topics.iter().flatten().cloned().collect();
    let released: Vec<String> = args
        .allow_command_topics
        .iter()
        .flatten()
        .cloned()
        .collect();

    info!("Publishing topics: {:?}", include);
    info!("Ignoring topics: {:?}", ignore);
    if !released.is_empty() {
        warn!(
            "Recorded commands can move the robot, publishing allowed on: {}",
            released.join(", ")
        );
    }

    let selection = topics::select(recorded, &include, &ignore, &released, host);
    for topic in &selection.held_back {
        info!("Holding back {topic}, which commands the robot");
    }
    for topic in &selection.invalid {
        warn!("Not publishing {topic}, which is not a valid topic name");
    }
    info!("Topics to publish: {:#?}", selection.publish.keys());
    selection
}

fn unix_nanos(time: SystemTime) -> u64 {
    time.duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX))
}

/// Nanoseconds to add to `from` to get `to`.
fn offset_between(from: u64, to: u64) -> i64 {
    let offset = i128::from(to) - i128::from(from);
    offset.clamp(i64::MIN.into(), i64::MAX.into()) as i64
}

fn main() {
    // SAFETY: no other thread has been started.
    unsafe { scrub_empty_env::<Args>(KEEP) };

    let args = Args::parse();

    let stdout_log = tracing_subscriber::fmt::layer()
        .pretty()
        .with_filter(args.rust_log);

    let journald = match tracing_journald::layer() {
        Ok(journald) => Some(journald.with_filter(args.rust_log)),
        Err(_) => None,
    };

    let (tracy, tracy_handle) = args
        .tracy
        .then(|| reload::Layer::new(None::<tracing_tracy::TracyLayer>))
        .unzip();
    let tracy = tracy.map(|layer| layer.with_filter(args.rust_log));

    let subscriber = Registry::default()
        .with(stdout_log)
        .with(journald)
        .with(tracy);
    tracing::subscriber::set_global_default(subscriber).expect("setting default subscriber failed");
    tracing_log::LogTracer::init().unwrap();

    let mapped = match map_mcap(&args.mcap) {
        Ok(v) => v,
        Err(e) => {
            error!("Could not open mcap file: {:?}", e);
            process::exit(1);
        }
    };
    info!("Opened MCAP file {:?}", args.mcap);

    let summary = Summary::read(&mapped).ok().flatten();
    let topics = get_topics(&mapped, summary.as_ref());

    let service_handler = ServiceHandler::new();
    let host = match hostname_to_remove(&args, &mapped, summary.as_ref(), &topics, &service_handler)
    {
        Ok(host) => host,
        Err(e) => {
            error!("Could not replay {:?}: {e}", args.mcap);
            process::exit(1);
        }
    };

    if args.list {
        if topics.is_empty() {
            println!("Did not find any topics in MCAP");
            return;
        }
        for t in topics {
            match without_host(&t, host.as_deref()) {
                (name, true) => println!("/{name}"),
                _ => println!("{t}"),
            }
        }
        return;
    }

    let selection = select_topics(&args, topics, host.as_deref());

    let has_h264 = has_h264(&mapped, summary.as_ref(), &selection);
    let device = has_h264.then(|| {
        let backend = env::var_os(CODEC_BACKEND);
        DecoderDevice::choose(backend, env::var_os(DECODER_DEVICE), &SystemDevices)
    });
    // SAFETY: no other thread has been started.
    let backend = device.map(|device| unsafe { use_decoder_device(device) });

    let _tracy = tracy_handle.map(|handle| {
        let client = tracy_client::Client::start();
        if let Err(e) = handle.reload(Some(tracing_tracy::TracyLayer::default())) {
            warn!("Could not trace to Tracy: {e}");
        }
        client
    });

    let run = Arc::new(AtomicBool::new(true));
    let run_clone = run.clone();
    ctrlc::set_handler(move || {
        if !run_clone.fetch_and(false, Ordering::Relaxed) {
            process::exit(0);
        }
    })
    .expect("Error setting Ctrl-C handler");

    if args.system {
        info!("Stopping system services before replay");
        if let Err(e) =
            service_handler.stop_services(selection.publish.values().map(|k| k.as_str()))
        {
            error!("{e}");
            process::exit(1);
        }
    } else {
        info!("Keeping system services running");
    }

    let session = zenoh::open(args.clone()).wait().unwrap();
    let result = replay(
        &args,
        &mapped,
        summary.as_ref(),
        &selection,
        &session,
        backend,
        &run,
    );
    drop(session);
    if let Err(e) = result {
        error!("Could not replay {:?}: {e}", args.mcap);
        process::exit(1);
    }
}

/// Whether a selected topic of the recording holds H.264 video.
fn has_h264(data: &[u8], summary: Option<&Summary>, selection: &Selection) -> bool {
    let is_video = |channel: &Channel| {
        let schema = channel.schema.as_ref();
        schema.is_some_and(|s| s.name == SCHEMA_COMPRESSED_VIDEO)
            && selection.publish.contains_key(&channel.topic)
    };
    let recorded = summary.filter(|s| !s.channels.is_empty());
    if recorded.is_some_and(|s| !s.channels.values().any(|c| is_video(c))) {
        return false;
    }
    messages(data).is_ok_and(|messages| {
        messages
            .filter(|message| is_video(&message.channel))
            .any(|message| {
                FoxgloveCompressedVideo::<&[u8]>::from_cdr(&message.data)
                    .is_ok_and(|video| video.format() == "h264")
            })
    })
}

/// Names a device that was found in the environment, and returns the backend
/// to open.
///
/// # Safety
/// No other thread may be running.
unsafe fn use_decoder_device(device: DecoderDevice) -> CodecBackend {
    match device {
        DecoderDevice::Named(name) => {
            info!("Decoding H.264 with {}", name.display());
            CodecBackend::V4L2
        }
        DecoderDevice::Found(path) => {
            info!("Decoding H.264 with {}", path.display());
            env::set_var(DECODER_DEVICE, path);
            CodecBackend::V4L2
        }
        DecoderDevice::Hantro => {
            info!("Decoding H.264 with the Hantro library");
            CodecBackend::Hantro
        }
        DecoderDevice::Missing => {
            info!("No V4L2 device decodes H.264, trying the Hantro library");
            CodecBackend::Hantro
        }
    }
}

fn open_decoder(backend: CodecBackend, max_kept: usize) -> Option<VideoDecoder> {
    VideoDecoder::new(backend, max_kept)
        .inspect_err(|e| {
            error!("Could not open video decoder, H.264 is published without pictures in this loop: {e}");
        })
        .ok()
}

/// Publishes the selected topics of a recording on `session` until `run` is
/// cleared, or once with `--one-shot`. H.264 is decoded with `backend` from the
/// first key frame of each pass.
///
/// # Errors
///
/// When the recording cannot be read, or when a pass has nothing to send.
fn replay(
    args: &Args,
    data: &[u8],
    summary: Option<&Summary>,
    selection: &Selection,
    session: &Session,
    backend: Option<CodecBackend>,
    run: &AtomicBool,
) -> Result<(), Box<dyn Error>> {
    let published = |topic: &str| selection.publish.contains_key(topic);
    let timeline = Timeline::read(data, summary, &published)?;
    if args.restamp && !timeline.keeps_log_gaps() {
        warn!(
            "The recording has a clock step or a pause that is shortened. After it, the stamps \
             of --restamp are not current, and a running model skips pictures or reads ones that \
             are too old"
        );
    }
    let timestamp_id = TimestampId::from(session.zid());
    let src_pid = process::id();
    let mut restamper = Restamper::default();
    let mut handles = Handles::default();

    // Hal-backed RGBA image publisher. Lives across replay-loop restarts;
    // its pre-allocated destination ring and inode-keyed source cache are
    // never invalidated. Disabled when --camera-image-topic is empty.
    let mut hal_publisher = if args.camera_image_topic.is_empty() {
        None
    } else {
        Some(HalImagePublisher::new(
            args.camera_image_topic.clone(),
            args.camera_image_buffers,
        ))
    };

    let mut video_decoder: Option<VideoDecoder> = None;
    let mut max_kept = backend.map_or(0, most_kept);

    loop {
        info!("Replaying MCAP file {:?}", args.mcap);
        if video_decoder
            .as_ref()
            .is_some_and(VideoDecoder::needs_replacement)
        {
            video_decoder = None;
            if let Some(publisher) = &mut hal_publisher {
                publisher.release_sources();
            }
        }
        match &mut video_decoder {
            Some(decoder) => decoder.start_pass(),
            None => video_decoder = backend.and_then(|b| open_decoder(b, max_kept)),
        }

        let mut has_h264 = false;
        let mut first: Option<Start> = None;
        let mut jpeg_stream: Option<JpegStream> = None;
        let mut frame_seq = 0u64;
        let mut frame_cdr = Vec::new();

        let messages = messages(data)?
            .enumerate()
            .filter(|(_, message)| published(&message.channel.topic));
        let messages = Schedule::new(messages, timeline.times()?)
            .map(|(_, due, message)| Item { due, message });
        let mut upcoming = Upcoming::new(messages, is_compressed_video);

        let mut ready: Option<Picture> = None;
        let mut has_video_ahead = false;
        if let Some(decoder) = &mut video_decoder {
            while ready.is_none() && run.load(Ordering::Relaxed) {
                match decode_next(decoder, &mut upcoming) {
                    Some(picture) => ready = picture,
                    None => break,
                }
            }
        }

        while let Some(Item { due, message }) = upcoming.peek() {
            if !run.load(Ordering::Relaxed) {
                return Ok(());
            }
            let schema = schema_name(message).to_string();
            if schema == SCHEMA_DMA_BUFFER || schema == SCHEMA_CAMERA_FRAME {
                // Recorded DMA/CameraFrame handles are process-local and stale.
                upcoming.pop();
                continue;
            }

            let due = *due;
            let start = first.get_or_insert_with(|| {
                let picture = ready.as_ref().map_or(due, |picture| picture.origin.due);
                Start::now(due, message.log_time, picture)
            });
            let restamp_offset = if args.restamp {
                start.restamp_offset
            } else {
                0
            };

            if let Some(decoder) = &mut video_decoder {
                if let Some(picture) = ready.take_if(|picture| picture.origin.due <= due) {
                    start.wait_until(picture.origin.due, args.replay_speed);
                    let time = picture.origin.time.saturating_add_signed(restamp_offset);
                    let output = Output {
                        session,
                        timestamp: output::timestamp(time, timestamp_id),
                    };
                    publish_picture(
                        decoder,
                        &picture,
                        restamp::shifted(picture.origin.stamp, restamp_offset),
                        src_pid,
                        &mut handles,
                        &mut frame_seq,
                        &mut frame_cdr,
                        args,
                        &output,
                        hal_publisher.as_mut(),
                    );
                    args.tracy.then(|| secondary_frame_mark!("h264"));
                    decoder.keep(picture.frame);
                    let next = decode_next(decoder, &mut upcoming);
                    has_video_ahead = next.is_some();
                    ready = next.flatten();
                    continue;
                }
                if ready.is_none() && (!has_video_ahead || schema == SCHEMA_COMPRESSED_VIDEO) {
                    let next = decode_next(decoder, &mut upcoming);
                    has_video_ahead = next.is_some();
                    ready = next.flatten();
                    if ready.is_some() {
                        continue;
                    }
                }
            }

            let Some(Item { mut message, .. }) = upcoming.pop() else {
                break;
            };
            let Some(key) = selection.publish.get(&message.channel.topic) else {
                continue;
            };
            start.wait_until(due, args.replay_speed);

            let mut publish_time = match message.publish_time {
                0 => message.log_time,
                time => time,
            };
            if args.restamp {
                restamper.shift(&message.channel, message.data.to_mut(), restamp_offset);
                publish_time = publish_time.saturating_add_signed(restamp_offset);
            }
            let output = Output {
                session,
                timestamp: output::timestamp(publish_time, timestamp_id),
            };

            if schema == SCHEMA_COMPRESSED_VIDEO {
                has_h264 = true;
            }

            // we don't use jpeg for DMA buffer when h264 is present
            if !has_h264 && schema == "sensor_msgs/msg/CompressedImage" {
                stream_jpeg(
                    &message,
                    &mut jpeg_stream,
                    src_pid,
                    &mut frame_seq,
                    &mut frame_cdr,
                    args,
                    &output,
                    hal_publisher.as_mut(),
                );
                args.tracy.then(|| secondary_frame_mark!("jpeg"));
            }

            info_span!("publish").in_scope(|| {
                let encoding = output::encoding(&message.channel.message_encoding, &schema);
                if let Err(e) = output.put(key, message.data.as_ref(), encoding) {
                    error!("Error sending message: {e}");
                }
            });

            args.tracy.then(frame_mark);
        }

        if let Some(decoder) = &video_decoder {
            max_kept = decoder.max_kept();
            decoder.end_pass();
        }
        if first.is_none() {
            return Err("nothing was selected to publish".into());
        }
        if args.one_shot || !run.load(Ordering::Relaxed) {
            return Ok(());
        }
        info!("Replay finished, starting over...");
    }
}

fn schema_name<'a>(message: &'a Message) -> &'a str {
    let schema = message.channel.schema.as_ref();
    schema.map_or("", |schema| &schema.name)
}

fn is_compressed_video(message: &Message) -> bool {
    schema_name(message) == SCHEMA_COMPRESSED_VIDEO
}

/// Start of one pass through a recording.
struct Start {
    /// Playback time of the message or picture sent first.
    due: i128,
    instant: Instant,
    /// Nanoseconds from the log time of a message sent at that playback time to
    /// the current time.
    restamp_offset: i64,
}

impl Start {
    /// Starts with the message that is due at `due`, or with a picture that is
    /// due earlier.
    fn now(due: i128, log_time: u64, picture: i128) -> Self {
        let log_time = log_time.saturating_sub(timeline::offset(picture, due));
        Self {
            due: due.min(picture),
            instant: Instant::now(),
            restamp_offset: offset_between(log_time, unix_nanos(SystemTime::now())),
        }
    }

    /// Sleeps until the playback time `due` at `speed`.
    fn wait_until(&self, due: i128, speed: f64) {
        let due = Duration::from_nanos(timeline::offset(self.due, due));
        let due = Duration::try_from_secs_f64(due.as_secs_f64() / speed).unwrap_or(Duration::MAX);
        sleep(due.saturating_sub(self.instant.elapsed()));
    }
}

/// Passes the next video message to `decoder`, and returns the picture that
/// comes out, if any. Returns `None` when there is no video message to pass.
#[instrument(skip_all)]
fn decode_next<I: Iterator<Item = Item>>(
    decoder: &mut VideoDecoder,
    upcoming: &mut Upcoming<I>,
) -> Option<Option<Picture>> {
    let Item { due, message } = upcoming.next_video()?;
    let video = match FoxgloveCompressedVideo::<&[u8]>::from_cdr(&message.data) {
        Ok(v) => v,
        Err(e) => {
            error!("Could not deserialize CompressedVideo message: {:?}", e);
            return Some(None);
        }
    };
    if video.format() != "h264" {
        error!("Unsupported CompressedVideo format {}", video.format());
        return Some(None);
    }
    let origin = origin_of(*due, message, video.stamp());
    match decoder.decode_h264_msg(video.data(), origin) {
        Ok(Some((frame, origin))) => Some(Some(Picture {
            frame,
            origin,
            frame_id: video.frame_id().to_owned(),
        })),
        Ok(None) => Some(None),
        Err(e) => {
            error!("Could not decode video message: {:?}", e);
            Some(None)
        }
    }
}

/// When to publish the picture of a video message that is due at `due`: at the
/// playback time of its `stamp`, but at most [`AHEAD`] before the message, or
/// with the message when the stamp is later or more than [`MAX_AGE`] earlier.
fn origin_of(due: i128, message: &Message, stamp: Time) -> Origin {
    let nanos = i128::from(stamp.sec) * 1_000_000_000 + i128::from(stamp.nanosec);
    let age = i128::from(message.log_time) - nanos;
    let age = u64::try_from(age)
        .ok()
        .filter(|age| Duration::from_nanos(*age) <= MAX_AGE)
        .map_or(0, |age| age.min(AHEAD.as_nanos() as u64));
    let time = match message.publish_time {
        0 => message.log_time,
        time => time,
    };
    Origin {
        stamp,
        due: due.saturating_sub(age.into()),
        time: time.saturating_sub(age),
    }
}

/// Publishes a decoded picture as `CameraFrame`, and as RGBA image when that is
/// enabled.
#[instrument(skip_all)]
#[allow(clippy::too_many_arguments)]
fn publish_picture(
    decoder: &VideoDecoder,
    picture: &Picture,
    stamp: Time,
    src_pid: u32,
    handles: &mut Handles,
    frame_seq: &mut u64,
    frame_cdr: &mut Vec<u8>,
    args: &Args,
    output: &Output,
    hal_publisher: Option<&mut HalImagePublisher>,
) {
    let Picture {
        frame, frame_id, ..
    } = picture;
    if let Err(e) = publish_frame_camera(
        frame,
        stamp,
        frame_id,
        src_pid,
        handles,
        decoder.max_kept() + 1,
        frame_seq,
        frame_cdr,
        &args.dma_topic,
        output,
    ) {
        error!("Failed to publish CameraFrame: {:?}", e);
    }

    if let Some(publisher) = hal_publisher {
        let (vw, vh) = match decoder.crop() {
            Ok(c) => (c.width() as u32, c.height() as u32),
            Err(e) => {
                warn!("hal publish skipped — decoder crop unavailable: {:?}", e);
                return;
            }
        };
        if let Err(e) = publisher.publish_from_frame(frame, vw, vh, stamp, frame_id, output) {
            warn!("hal image publish failed: {:?}", e);
        }
    }
}

#[instrument(skip_all)]
#[allow(clippy::too_many_arguments)]
fn stream_jpeg(
    message: &Message,
    jpeg_stream: &mut Option<JpegStream>,
    src_pid: u32,
    frame_seq: &mut u64,
    frame_cdr: &mut Vec<u8>,
    args: &Args,
    output: &Output,
    hal_publisher: Option<&mut HalImagePublisher>,
) {
    let image = match CompressedImage::<&[u8]>::from_cdr(&message.data) {
        Ok(v) => v,
        Err(e) => {
            error!("Could not deserialize CompressedImage message: {:?}", e);
            return;
        }
    };
    if image.format() != "jpeg" {
        error!("Unsupported CompressedImage format {}", image.format());
        return;
    }

    if jpeg_stream.is_none() {
        match JpegStream::new() {
            Ok(v) => jpeg_stream.insert(v),
            Err(e) => {
                error!("Could not open jpeg stream: {:?}", e);
                return;
            }
        };
    }
    let jpeg_stream = jpeg_stream.as_mut().unwrap();

    let tensor = match jpeg_stream.decode(image.data()) {
        Ok(t) => t,
        Err(e) => {
            error!("Could not decode jpeg message: {:?}", e);
            return;
        }
    };

    let stamp = image.stamp();
    let frame_id = image.frame_id();

    if let Err(e) = publish_tensor_camera(
        tensor,
        stamp,
        frame_id,
        src_pid,
        frame_seq,
        frame_cdr,
        &args.dma_topic,
        output,
    ) {
        error!("Failed to publish CameraFrame: {:?}", e);
    }

    if let Some(publisher) = hal_publisher {
        let vw = tensor.width().unwrap_or(0) as u32;
        let vh = tensor.height().unwrap_or(0) as u32;
        if let Err(e) = publisher.publish_from_tensor(tensor, vw, vh, stamp, frame_id, output) {
            warn!("hal image publish failed: {:?}", e);
        }
    }
}

/// Publish a videostream Frame as a `CameraFrame` carrying decoder-native NV12.
#[allow(clippy::too_many_arguments)]
fn publish_frame_camera(
    frame: &Frame,
    stamp: Time,
    frame_id: &str,
    pid: u32,
    handles: &mut Handles,
    count: usize,
    seq: &mut u64,
    cdr: &mut Vec<u8>,
    topic: &str,
    output: &Output,
) -> Result<(), Box<dyn Error>> {
    // SAFETY: `frame` keeps the descriptor open.
    let buffer = unsafe { BorrowedFd::borrow_raw(frame.handle()?) };
    let width = frame.width()? as u32;
    let height = frame.height()? as u32;
    let stride = frame.stride()? as u32;
    let fourcc = frame.fourcc()?;
    let format = PixelFormat::from_fourcc(fourcc).ok_or_else(|| {
        format!(
            "unsupported decoder fourcc {:?}",
            String::from_utf8_lossy(&fourcc.to_le_bytes())
        )
    })?;
    let length = dma_buffer_length(format, stride, height)?;
    let fd = handles.assign(buffer, count)?;

    publish_camera_frame(
        stamp, frame_id, pid, fd, width, height, stride, format, length, seq, cdr, topic, output,
    )
}

/// Publish a hal NV12 dma-buf TensorDyn as a `CameraFrame`.
#[allow(clippy::too_many_arguments)]
fn publish_tensor_camera(
    tensor: &TensorDyn,
    stamp: Time,
    frame_id: &str,
    pid: u32,
    seq: &mut u64,
    cdr: &mut Vec<u8>,
    topic: &str,
    output: &Output,
) -> Result<(), Box<dyn Error>> {
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (tensor, stamp, frame_id, pid, seq, cdr, topic, output);
        Err("CameraFrame dma-buf publish requires Linux".into())
    }
    #[cfg(target_os = "linux")]
    {
        let fd = tensor.dmabuf()?.as_raw_fd();
        let width = tensor.width().ok_or("tensor missing width")? as u32;
        let height = tensor.height().ok_or("tensor missing height")? as u32;
        let stride = tensor
            .effective_row_stride()
            .map(|s| s as u32)
            .unwrap_or(width);
        let length = dma_buffer_length(PixelFormat::Nv12, stride, height)?;

        publish_camera_frame(
            stamp,
            frame_id,
            pid,
            fd,
            width,
            height,
            stride,
            PixelFormat::Nv12,
            length,
            seq,
            cdr,
            topic,
            output,
        )
    }
}

/// Total dma-buf byte length for a decoder-/camera-native frame layout.
///
/// `stride` is the row stride in bytes for the primary (luma) plane.
/// Returns an error for formats the camera contract doesn't define.
fn dma_buffer_length(format: PixelFormat, stride: u32, height: u32) -> Result<u32, Box<dyn Error>> {
    let stride = stride as u64;
    let height = height as u64;
    let bytes: u64 = match format {
        // NV12: stride*height (Y plane) + stride*height/2 (interleaved UV).
        PixelFormat::Nv12 => stride * height * 3 / 2,
        // YUYV: packed 4:2:2, 2 bytes per pixel — stride already accounts.
        PixelFormat::Yuyv => stride * height,
        other => {
            return Err(format!(
                "unsupported camera format {:?} for length computation",
                other.as_str()
            )
            .into())
        }
    };
    Ok(bytes as u32)
}

/// Bytes per addressing-grid sample along the width axis.
///
/// Tensor `shape` is `[height, width]`, not the byte layout. Packed YUYV
/// stores two bytes per pixel; NV12 luma is one; packed RGB variants follow
/// their channel count.
fn pixel_stride_bytes(format: PixelFormat) -> i64 {
    match format.layout() {
        PixelLayout::Packed => format.channels() as i64,
        _ => 1,
    }
}

/// Encode and publish a CameraFrame matching the live camera 4.x wire contract:
/// single-plane contiguous DMA-BUF, U8 dtype, HAL wire format name, empty
/// colorimetry.
#[allow(clippy::too_many_arguments)]
fn publish_camera_frame(
    stamp: Time,
    frame_id: &str,
    pid: u32,
    fd: i32,
    width: u32,
    height: u32,
    stride: u32,
    format: PixelFormat,
    length: u32,
    seq: &mut u64,
    cdr: &mut Vec<u8>,
    topic: &str,
    output: &Output,
) -> Result<(), Box<dyn Error>> {
    *seq += 1;
    encode_camera_frame(
        stamp, frame_id, *seq, pid, width, height, format, fd, stride, length, cdr,
    )?;
    let enc = Encoding::APPLICATION_CDR.with_schema(SCHEMA_CAMERA_FRAME);
    output.put(topic, cdr.as_slice(), enc)?;
    debug!(
        "Sent CameraFrame on {topic} seq={seq} fd={fd} {width}x{height} \
         stride={stride} format={} length={length}",
        format.as_str()
    );
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn encode_camera_frame(
    stamp: Time,
    frame_id: &str,
    seq: u64,
    pid: u32,
    width: u32,
    height: u32,
    format: PixelFormat,
    plane_fd: i32,
    plane_stride: u32,
    plane_len: u32,
    cdr: &mut Vec<u8>,
) -> Result<(), Box<dyn Error>> {
    let shape = [height as u64, width as u64];
    let strides = [plane_stride as i64, pixel_stride_bytes(format)];
    let plane = TensorPlaneView {
        handle: plane_fd as i64,
        offset: 0,
        stride: plane_stride as u64,
        size: plane_len as u64,
        used: plane_len as u64,
        modifier: 0,
        handle_bytes: &[],
        data: &[],
    };
    let tensor = TensorFields {
        storage_kind: TENSOR_STORAGE_KIND_DMA_BUF,
        pid,
        fence_fd: -1,
        dtype: TENSOR_DTYPE_U8,
        quant_axis: -2,
        shape: &shape,
        strides: &strides,
        quant_scales: &[],
        quant_zero_points: &[],
        format: format.as_str().into(),
        color_space: "".into(),
        color_transfer: "".into(),
        color_encoding: "".into(),
        color_range: "".into(),
        planes: std::slice::from_ref(&plane),
    };
    CameraFrame::builder()
        .stamp(stamp)
        .frame_id(frame_id)
        .seq(seq)
        .tensor(&tensor)
        .encode_into_vec(cdr)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::topics::COMMAND_TOPICS;

    #[test]
    fn pixel_stride_bytes_matches_camera() {
        assert_eq!(pixel_stride_bytes(PixelFormat::Nv12), 1);
        assert_eq!(pixel_stride_bytes(PixelFormat::Yuyv), 2);
        assert_eq!(pixel_stride_bytes(PixelFormat::Rgb), 3);
        assert_eq!(pixel_stride_bytes(PixelFormat::Rgba), 4);
        assert_eq!(pixel_stride_bytes(PixelFormat::Grey), 1);
    }

    #[test]
    fn tensor_codes_match_hal_vocabulary() {
        assert_eq!(
            TENSOR_STORAGE_KIND_DMA_BUF,
            TensorMemory::from_str_code("dmabuf")
                .map(TensorMemory::code)
                .unwrap()
        );
        assert_eq!(
            TENSOR_DTYPE_U8,
            DType::from_str_code("u8").map(DType::code).unwrap()
        );
    }

    #[test]
    fn dma_buffer_length_follows_format() {
        assert_eq!(
            dma_buffer_length(PixelFormat::Nv12, 1920, 1080).unwrap(),
            1920 * 1080 * 3 / 2
        );
        assert_eq!(
            dma_buffer_length(PixelFormat::Yuyv, 3840, 1080).unwrap(),
            3840 * 1080
        );
        assert!(dma_buffer_length(PixelFormat::Rgba, 7680, 1080).is_err());
    }

    #[test]
    fn camera_frame_embeds_dma_plane_with_hal_u8_dtype() {
        let mut cdr = Vec::new();
        encode_camera_frame(
            Time { sec: 1, nanosec: 2 },
            "camera",
            42,
            1000,
            1920,
            1080,
            PixelFormat::Nv12,
            7,
            1920,
            1920 * 1080 * 3 / 2,
            &mut cdr,
        )
        .expect("CameraFrame CDR build must succeed");

        let cf = CameraFrame::<&[u8]>::from_cdr(cdr.as_slice()).unwrap();
        assert_eq!(cf.seq(), 42);
        assert_eq!(cf.frame_id(), "camera");
        assert_eq!(cf.stamp(), Time { sec: 1, nanosec: 2 });

        let t = cf.tensor();
        assert_eq!(t.storage_kind(), TENSOR_STORAGE_KIND_DMA_BUF);
        assert_eq!(t.dtype(), TENSOR_DTYPE_U8);
        assert_eq!(t.pid(), 1000);
        assert_eq!(t.fence_fd(), -1);
        assert_eq!(t.format(), PixelFormat::Nv12.as_str());
        assert_eq!(
            PixelFormat::from_str_code(t.format()),
            Some(PixelFormat::Nv12)
        );
        assert_eq!(t.shape().collect::<Vec<_>>(), vec![1080, 1920]);
        assert_eq!(t.strides().collect::<Vec<_>>(), vec![1920, 1]);
        assert_eq!(t.num_planes(), 1);
        let plane = t.plane_at(0).unwrap();
        assert_eq!(plane.handle, 7);
        assert_eq!(plane.stride, 1920);
        assert_eq!(plane.size, 1920 * 1080 * 3 / 2);
        assert!(plane.data.is_empty());
    }
    use crate::testing::{
        clock_step_metadata, logged, recording_host, stamp_of, stamped, warnings, Loopback,
        Recording, MS, SEC, T0,
    };
    use mcap::records::Metadata;
    use zenoh::sample::Sample;

    fn args(options: &[&str]) -> Args {
        Args::parse_from(["edgefirst-replay", "test.mcap"].iter().chain(options))
    }

    /// A recording with all command topics and two others behind a hostname,
    /// and one topic that only looks like it.
    fn recording_with_hostname(record: Option<Metadata>) -> Vec<u8> {
        let mut recording = Recording::new();
        if let Some(record) = record {
            recording.metadata(record);
        }
        for topic in COMMAND_TOPICS.iter().chain(&["camera/info", "status"]) {
            recording.json(&format!("/unit-7/{topic}"), T0, "{}");
        }
        recording.json("/Unit-7/imu", T0, "{}");
        recording.json("/unit-7", T0, "{}");
        recording.finish()
    }

    const WITHOUT_HOSTNAME: [&str; 4] = [
        "unit/camera/info",
        "unit/status",
        "unit/Unit-7/imu",
        "unit/unit-7",
    ];

    #[test]
    fn a_prefix_named_by_the_recording_is_removed() {
        let data = recording_with_hostname(Some(recording_host("unit-7", "/unit-7")));
        let (samples, _) = received(&data, &["--one-shot"]);
        assert_eq!(keys(&samples), WITHOUT_HOSTNAME);
    }

    #[test]
    fn the_option_removes_a_hostname_that_no_usable_record_names() {
        let options = ["--one-shot", "--recorded-hostname", "unit-7"];
        for record in [None, Some(recording_host("unit-7", "bad"))] {
            let (samples, _) = received(&recording_with_hostname(record), &options);
            assert_eq!(keys(&samples), WITHOUT_HOSTNAME);
        }
    }

    #[test]
    fn a_command_is_released_by_the_name_it_is_published_under() {
        let mut recording = Recording::new();
        for topic in ["/robot/cmd_vel", "/imu"] {
            recording.json(topic, T0, "{}");
        }
        let data = recording.finish();
        let removed = ["--recorded-hostname", "robot"];
        let release = |name| ["--allow-command-topics", name];
        for (options, command) in [
            (removed.to_vec(), None),
            ([removed, release("cmd_vel")].concat(), Some("unit/cmd_vel")),
            ([removed, release("robot/cmd_vel")].concat(), None),
            (
                release("robot/cmd_vel").to_vec(),
                Some("unit/robot/cmd_vel"),
            ),
            (release("cmd_vel").to_vec(), None),
        ] {
            let (samples, _) = received(&data, &[&options[..], &["--one-shot"]].concat());
            let expected: Vec<_> = command.into_iter().chain(["unit/imu"]).collect();
            assert_eq!(keys(&samples), expected, "{options:?}");
        }
    }

    type Logged = Vec<(log::Level, String)>;

    /// The hostname to remove from a recording, and what is logged about it.
    fn removal(
        topics: &[&str],
        record: Option<Metadata>,
        options: &[&str],
    ) -> (Result<Option<String>, String>, Logged) {
        let mut recording = Recording::new();
        if let Some(record) = record {
            recording.metadata(record);
        }
        for topic in topics {
            recording.json(topic, T0, "{}");
        }
        let data = recording.finish();
        let topics = get_topics(&data, None);
        let services = ServiceHandler::new();
        let mut host = Ok(None);
        let logged = logged(|| {
            host = hostname_to_remove(&args(options), &data, None, &topics, &services);
        });
        (host, logged)
    }

    const BEHIND: [&str; 4] = [
        "/unit-7/camera/info",
        "/unit-7/cmd_vel",
        "/unit-7/planner/goal",
        "/unit-7/base/cmd_vel",
    ];

    #[test]
    fn a_recording_that_does_not_name_its_host_is_only_reported() {
        let (host, logged) = removal(&BEHIND, None, &[]);
        assert_eq!(host, Ok(None));
        let [(log::Level::Warn, message)] = &logged[..] else {
            panic!("{logged:?}");
        };
        assert!(message.contains("--recorded-hostname unit-7"));
        assert!(message.contains("2 of the 4 topics would then be held back"));
    }

    #[test]
    fn ordinary_topics_are_kept_without_a_warning() {
        for topics in [
            &["/camera/info", "/imu"][..],
            &["/costmap/map", "/costmap/pose"],
            &["/cmd_vel"],
        ] {
            assert_eq!(removal(topics, None, &[]), (Ok(None), vec![]));
        }
    }

    #[test]
    fn a_recording_without_a_prefix_is_kept_and_its_host_logged() {
        let record = Some(recording_host("unit-7", ""));
        let (host, logged) = removal(&BEHIND, record, &[]);
        assert_eq!(host, Ok(None));
        let [(log::Level::Info, message)] = &logged[..] else {
            panic!("{logged:?}");
        };
        assert!(message.contains("Recorded on unit-7"));
    }

    #[test]
    fn the_topics_with_and_without_the_hostname_are_counted() {
        let topics = [&BEHIND[..], &["/unit-7", "/imu"]].concat();
        let record = Some(recording_host("unit-7", "/unit-7"));
        let option = ["--recorded-hostname", "unit-7"];
        for (record, options) in [(record, &[][..]), (None, &option)] {
            let (host, logged) = removal(&topics, record, options);
            assert_eq!(host.unwrap().as_deref(), Some("unit-7"));
            let [(log::Level::Info, message)] = &logged[..] else {
                panic!("{logged:?}");
            };
            assert!(message.contains("from 4 topics, 2 do not start with it"));
        }
        let (_, logged) = removal(&BEHIND, None, &["--recorded-hostname", "Unit-7"]);
        let [(log::Level::Warn, message)] = &logged[..] else {
            panic!("{logged:?}");
        };
        assert!(message.contains("from 0 topics, 4 do not start with it"));
    }

    #[test]
    fn a_usable_record_wins_over_the_option() {
        for prefix in ["", "/unit-7"] {
            for option in ["unit-7", "unit-8", "camera"] {
                let record = || Some(recording_host("unit-7", prefix));
                let (expected, without) = removal(&BEHIND, record(), &[]);
                let (host, logged) = removal(&BEHIND, record(), &["--recorded-hostname", option]);
                assert_eq!(host, expected);
                let (level, message) = &logged[0];
                assert_eq!(*level, log::Level::Warn);
                let ignoring = format!("Ignoring --recorded-hostname {option}");
                assert!(message.contains(&ignoring), "{message}");
                assert_eq!(logged[1..], without);
            }
        }
    }

    #[test]
    fn an_unusable_record_is_an_error() {
        let (host, _) = removal(&BEHIND, Some(recording_host("unit-7", "unit-7")), &[]);
        assert!(host.unwrap_err().contains("topic_prefix"));
    }

    /// Replays `data` and returns what a session without a namespace received,
    /// and how long the replay took.
    fn received(data: &[u8], options: &[&str]) -> (Vec<Sample>, Duration) {
        let sessions = Loopback::open();
        let subscriber = sessions.observe();
        let args = args(options);
        let summary = Summary::read(data).ok().flatten();
        let topics = get_topics(data, summary.as_ref());
        let services = ServiceHandler::new();
        let host = hostname_to_remove(&args, data, summary.as_ref(), &topics, &services).unwrap();
        let selection = select_topics(&args, topics, host.as_deref());
        let run = AtomicBool::new(true);
        let start = Instant::now();
        replay(
            &args,
            data,
            summary.as_ref(),
            &selection,
            &sessions.replay,
            None,
            &run,
        )
        .unwrap();
        let elapsed = start.elapsed();
        let mut samples = Vec::new();
        while let Ok(Some(sample)) = subscriber.recv_timeout(Duration::from_millis(500)) {
            samples.push(sample);
        }
        (samples, elapsed)
    }

    fn keys(samples: &[Sample]) -> Vec<&str> {
        samples.iter().map(|s| s.key_expr().as_str()).collect()
    }

    fn timestamp_nanos(sample: &Sample) -> u64 {
        sample.timestamp().unwrap().get_time().as_nanos()
    }

    fn recording_with_commands() -> Vec<u8> {
        let mut recording = Recording::new();
        recording.json("/status", T0, "{}");
        for topic in COMMAND_TOPICS {
            recording.json(&format!("/{topic}"), T0, "{}");
        }
        recording.json("/planner/plan", T0, "{}");
        recording.finish()
    }

    #[test]
    fn command_topics_are_not_sent_by_default() {
        let data = recording_with_commands();
        for options in [&["--one-shot"][..], &["--one-shot", "--topics", "**"]] {
            let (samples, _) = received(&data, options);
            assert_eq!(keys(&samples), ["unit/status", "unit/planner/plan"]);
        }
    }

    #[test]
    fn a_named_command_topic_is_sent() {
        let data = recording_with_commands();
        let (samples, _) = received(&data, &["--one-shot", "--allow-command-topics", "cmd_vel"]);
        assert_eq!(
            keys(&samples),
            ["unit/status", "unit/cmd_vel", "unit/planner/plan"]
        );
    }

    #[test]
    fn samples_carry_the_recorded_time_encoding_and_payload() {
        let mut recording = Recording::new();
        let id = recording.stamped_channel("/lidar/points");
        let publish_time = T0 - 12_345_678;
        recording.message(id, T0, publish_time, &stamped(T0 - 20 * MS));
        recording.json("/status", T0, "{\"mode\":1}");
        let (samples, _) = received(&recording.finish(), &["--one-shot"]);

        assert_eq!(keys(&samples), ["unit/lidar/points", "unit/status"]);
        assert_eq!(timestamp_nanos(&samples[0]), publish_time);
        assert_eq!(timestamp_nanos(&samples[1]), T0);
        assert_eq!(
            samples[0].encoding().to_string(),
            "application/cdr;test_msgs/msg/Stamped"
        );
        assert_eq!(samples[1].encoding().to_string(), "application/json");
        assert_eq!(
            samples[0].payload().to_bytes().as_ref(),
            stamped(T0 - 20 * MS)
        );
        assert_eq!(samples[1].payload().to_bytes().as_ref(), b"{\"mode\":1}");
    }

    #[test]
    fn a_message_logged_before_the_first_does_not_stall() {
        let mut recording = Recording::new();
        recording.json("/status", T0, "{}");
        recording.json("/imu", T0 - 38_000, "{}");
        recording.json("/status", T0 + 200 * MS, "{}");
        let (samples, elapsed) = received(&recording.finish(), &["--one-shot"]);
        assert_eq!(samples.len(), 3);
        assert!(elapsed >= Duration::from_millis(200), "{elapsed:?}");
        assert!(elapsed < Duration::from_secs(2), "{elapsed:?}");
    }

    #[test]
    fn a_message_written_early_does_not_delay_the_others() {
        let mut recording = Recording::new();
        recording.json("/status", T0, "0");
        recording.json("/planner/plan", T0 + 600 * MS, "600");
        for i in 1..=5 {
            recording.json("/status", T0 + i * 100 * MS, &(i * 100).to_string());
        }
        let data = recording.finish();
        let sessions = Loopback::open();
        let arrivals = std::sync::Mutex::new(Vec::new());
        let subscriber = sessions.observe();
        let args = args(&["--one-shot"]);
        let summary = Summary::read(&data).unwrap();
        let selection = select_topics(&args, get_topics(&data, summary.as_ref()), None);
        std::thread::scope(|scope| {
            scope.spawn(|| {
                while let Ok(Some(sample)) = subscriber.recv_timeout(Duration::from_secs(2)) {
                    let due: u64 = sample.payload().try_to_string().unwrap().parse().unwrap();
                    arrivals.lock().unwrap().push((due, Instant::now()));
                }
            });
            let run = AtomicBool::new(true);
            let session = &sessions.replay;
            replay(
                &args,
                &data,
                summary.as_ref(),
                &selection,
                session,
                None,
                &run,
            )
            .unwrap();
        });
        let arrivals = arrivals.into_inner().unwrap();
        assert_eq!(arrivals.len(), 7);
        for (i, (due, at)) in arrivals.iter().enumerate() {
            assert_eq!(*due, i as u64 * 100);
            let late = (*at - arrivals[0].1).as_millis().abs_diff(u128::from(*due));
            assert!(late < 90, "{due} ms message is {late} ms off");
        }
    }

    #[test]
    fn clock_steps_play_through_and_are_not_sent() {
        for recorded in [true, false] {
            let mut recording = Recording::new();
            for i in 0..5 {
                recording.json("/status", T0 + i * 50 * MS, "{}");
            }
            let after = T0 + 3600 * SEC;
            if recorded {
                recording.metadata(clock_step_metadata(T0 + 225 * MS, 3600 * SEC as i64));
                recording.json("/clock_step", after + 225 * MS, "{}");
            }
            for i in 5..10 {
                recording.json("/status", after + i * 50 * MS, "{}");
            }
            let (samples, elapsed) = received(&recording.finish(), &["--one-shot"]);
            assert_eq!(keys(&samples), ["unit/status"; 10]);
            assert!(elapsed >= Duration::from_millis(450), "{elapsed:?}");
            assert!(elapsed < Duration::from_secs(3), "{elapsed:?}");
        }
    }

    #[test]
    fn a_loop_ends_with_an_error_when_nothing_was_selected() {
        let mut recording = Recording::new();
        recording.json("/cmd_vel", T0, "{}");
        let data = recording.finish();
        let sessions = Loopback::open();
        let args = args(&[]);
        let selection = select_topics(&args, get_topics(&data, None), None);
        let run = AtomicBool::new(true);
        let (done, finished) = std::sync::mpsc::channel();
        let ended = std::thread::scope(|scope| {
            scope.spawn(|| {
                let result = replay(&args, &data, None, &selection, &sessions.replay, None, &run);
                let _ = done.send(result.map_err(|e| e.to_string()));
            });
            let ended = finished.recv_timeout(Duration::from_secs(5));
            run.store(false, Ordering::Relaxed);
            ended
        });
        assert_eq!(ended, Ok(Err("nothing was selected to publish".into())));
    }

    #[test]
    fn a_file_without_an_end_is_replayed() {
        let mut recording = Recording::new();
        recording.json("/status", T0, "{}");
        let (samples, _) = received(&recording.truncated(), &["--one-shot"]);
        assert_eq!(keys(&samples), ["unit/status"]);
    }

    #[test]
    fn the_replay_speed_scales_the_gaps() {
        let mut recording = Recording::new();
        for i in 0..5 {
            recording.json("/status", T0 + i * 200 * MS, "{}");
        }
        let (_, elapsed) = received(&recording.finish(), &["--one-shot", "--replay-speed", "4"]);
        assert!(elapsed >= Duration::from_millis(200), "{elapsed:?}");
        assert!(elapsed < Duration::from_millis(790), "{elapsed:?}");
    }

    #[test]
    fn restamped_loops_each_start_at_the_current_time() {
        const LATENCY: u64 = 30 * MS;
        let mut recording = Recording::new();
        let id = recording.stamped_channel("/lidar/points");
        for i in 0..4 {
            let log_time = T0 + i * 100 * MS;
            recording.message(id, log_time, log_time, &stamped(log_time - LATENCY));
        }
        let data = recording.finish();

        let sessions = Loopback::open();
        let subscriber = sessions.observe();
        let args = args(&["--restamp"]);
        let summary = Summary::read(&data).unwrap();
        let selection = select_topics(&args, get_topics(&data, summary.as_ref()), None);
        let run = AtomicBool::new(true);
        let samples: Vec<(Sample, u64)> = std::thread::scope(|scope| {
            scope.spawn(|| {
                replay(
                    &args,
                    &data,
                    summary.as_ref(),
                    &selection,
                    &sessions.replay,
                    None,
                    &run,
                )
                .unwrap();
            });
            let samples = (0..8)
                .map_while(|_| subscriber.recv_timeout(Duration::from_secs(5)).ok()?)
                .map(|sample| (sample, unix_nanos(SystemTime::now())))
                .collect();
            run.store(false, Ordering::Relaxed);
            samples
        });
        assert_eq!(samples.len(), 8);

        let stamp = |i: usize| stamp_of(&samples[i].0.payload().to_bytes());
        for loop_start in [0, 4] {
            assert!(stamp(loop_start).abs_diff(samples[loop_start].1) < SEC);
            for i in 0..4 {
                let at = loop_start + i;
                assert_eq!(stamp(at) - stamp(loop_start), i as u64 * 100 * MS);
                assert_eq!(timestamp_nanos(&samples[at].0), stamp(at) + LATENCY);
            }
        }
        assert!(stamp(4) - stamp(0) >= 300 * MS);
    }

    /// Replays `data` in a loop until `count` samples are received, and
    /// returns them.
    fn received_in_a_loop(data: &[u8], options: &[&str], count: usize) -> Vec<Sample> {
        let sessions = Loopback::open();
        let subscriber = sessions.observe();
        let args = args(options);
        let summary = Summary::read(data).unwrap();
        let selection = select_topics(&args, get_topics(data, summary.as_ref()), None);
        let run = AtomicBool::new(true);
        std::thread::scope(|scope| {
            scope.spawn(|| {
                replay(
                    &args,
                    data,
                    summary.as_ref(),
                    &selection,
                    &sessions.replay,
                    None,
                    &run,
                )
                .unwrap();
            });
            let samples = (0..count)
                .map_while(|_| subscriber.recv_timeout(Duration::from_secs(5)).ok()?)
                .collect();
            run.store(false, Ordering::Relaxed);
            samples
        })
    }

    #[test]
    fn command_topics_are_held_back_in_every_loop() {
        let samples = received_in_a_loop(&recording_with_commands(), &[], 6);
        assert_eq!(
            keys(&samples),
            ["unit/status", "unit/planner/plan"].repeat(3)
        );
    }

    #[test]
    fn releasing_a_command_topic_logs_a_warning() {
        let recorded = || HashSet::from(["/cmd_vel".to_string(), "/imu".to_string()]);
        let logged = warnings(|| {
            select_topics(
                &args(&["--allow-command-topics", "cmd_vel"]),
                recorded(),
                None,
            );
        });
        assert_eq!(logged.len(), 1, "{logged:?}");
        assert!(logged[0].contains("can move the robot") && logged[0].contains("cmd_vel"));
        let logged = warnings(|| {
            select_topics(&args(&[]), recorded(), None);
        });
        assert!(logged.is_empty(), "{logged:?}");
    }

    #[test]
    fn restamped_times_keep_a_clock_step() {
        for size in [3600 * SEC as i64, -3600 * SEC as i64] {
            let mut recording = Recording::new();
            let id = recording.stamped_channel("/lidar/points");
            for i in 0..10 {
                let mut log_time = T0 + i * 50 * MS;
                if i == 5 {
                    recording.metadata(clock_step_metadata(T0 + 225 * MS, size));
                }
                if i >= 5 {
                    log_time = log_time.checked_add_signed(size).unwrap();
                }
                recording.message(id, log_time, log_time, &stamped(log_time));
            }
            let start = unix_nanos(SystemTime::now());
            let (samples, elapsed) = received(&recording.finish(), &["--one-shot", "--restamp"]);
            assert_eq!(samples.len(), 10);
            assert!(elapsed >= Duration::from_millis(450), "{elapsed:?}");
            assert!(elapsed < Duration::from_secs(3), "{elapsed:?}");

            let first = stamp_of(&samples[0].payload().to_bytes());
            assert!(first >= start && first - start < SEC);
            for (i, sample) in samples.iter().enumerate() {
                let step = if i < 5 { 0 } else { size };
                let expected = first + i as u64 * 50 * MS;
                let expected = expected.checked_add_signed(step).unwrap();
                assert_eq!(stamp_of(&sample.payload().to_bytes()), expected);
                assert_eq!(timestamp_nanos(sample), expected);
            }
        }
    }

    #[test]
    fn restamping_a_recording_with_a_clock_step_or_a_long_pause_logs_one_warning() {
        for (step, pause, options, expected) in [
            (3600 * SEC as i64, 0, &["--restamp", "--one-shot"][..], 1),
            (-3600 * SEC as i64, 0, &["--restamp", "--one-shot"], 1),
            (0, 3600 * SEC, &["--restamp", "--one-shot"], 1),
            (0, 0, &["--restamp", "--one-shot"], 0),
            (3600 * SEC as i64, 0, &["--one-shot"], 0),
        ] {
            let mut recording = Recording::new();
            if step != 0 {
                recording.metadata(clock_step_metadata(T0 + 225 * MS, step));
            }
            for i in 0..10 {
                let mut log_time = T0 + i * 50 * MS;
                if i >= 5 {
                    log_time = log_time.strict_add_signed(step) + pause;
                }
                recording.json("/status", log_time, "{}");
            }
            let data = recording.finish();
            let logged = warnings(|| {
                received(&data, options);
            });
            let about = logged.iter().filter(|m| m.contains("not current"));
            assert_eq!(about.count(), expected, "{step} {pause} {options:?}");
        }
    }

    #[test]
    fn a_message_without_a_publish_time_carries_its_log_time() {
        let mut recording = Recording::new();
        let id = recording.stamped_channel("/imu");
        recording.message(id, T0, 0, &stamped(T0));
        let (samples, _) = received(&recording.finish(), &["--one-shot"]);
        assert_eq!(timestamp_nanos(&samples[0]), T0);
    }

    #[test]
    fn restamp_offsets_do_not_overflow() {
        assert_eq!(offset_between(5, 3), -2);
        assert_eq!(offset_between(0, u64::MAX), i64::MAX);
        assert_eq!(offset_between(u64::MAX, 0), i64::MIN);
    }

    #[test]
    fn only_selected_h264_needs_a_decoder() {
        for (format, options, expected) in [
            (None, &[][..], false),
            (Some("h265"), &[], false),
            (Some("h264"), &["--ignore-topics", "camera/**"], false),
            (Some("h264"), &["--topics", "imu"], false),
            (Some("h264"), &[], true),
        ] {
            let mut recording = Recording::new();
            recording.json("/imu", T0, "{}");
            if let Some(format) = format {
                recording.video("/camera/h264", T0, format);
            }
            let data = recording.finish();
            let summary = Summary::read(&data).unwrap();
            for summary in [summary.as_ref(), None] {
                let selection = select_topics(&args(options), get_topics(&data, summary), None);
                assert_eq!(has_h264(&data, summary, &selection), expected);
            }
        }
    }
}
