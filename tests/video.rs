// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Use of the H.264 decoder by the program, with stand-ins for libvideostream
//! and the video devices.

use edgefirst_schemas::{
    builtin_interfaces::Time, edgefirst_msgs::CameraFrame, foxglove_msgs::FoxgloveCompressedVideo,
};
use mcap::{records::MessageHeader, Writer};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Cursor,
    net::TcpListener,
    path::{Path, PathBuf},
    process::{Child, Command},
    sync::Mutex,
    time::{Duration, Instant, SystemTime},
};
use zenoh::{Config, Wait};

const MS: u64 = 1_000_000;
const T0: u64 = 1_700_000_000_000 * MS;
const DEVICE: &str = "VSL_V4L2_DECODER_DEV";

/// Number of video frames in a recording, and the first key frame among them.
const FRAMES: u64 = 60;
const FIRST_KEY_FRAME: u64 = 13;
const IMU_SAMPLES: u64 = 200;

/// Decode call for the byte that is left after the last frame.
const LEFTOVER: &str = "decode other 1";

/// Definition of the messages with a video frame.
const VIDEO: &[u8] =
    b"builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format\n";

/// What a message with video holds.
#[derive(Clone, Copy, PartialEq)]
enum Content {
    KeyFrame,
    Frame,
    ParameterSet,
    TwoFrames,
}

fn key_frame_every_second(index: u64) -> Content {
    match index % 30 == FIRST_KEY_FRAME {
        true => Content::KeyFrame,
        false => Content::Frame,
    }
}

fn recording(format: &str, key_frames: bool) -> Vec<u8> {
    match key_frames {
        true => recording_of(format, key_frame_every_second),
        false => recording_of(format, |_| Content::Frame),
    }
}

/// A recording in which the seconds in the stamp of a video frame are its
/// index.
fn recording_of(format: &str, content: impl Fn(u64) -> Content) -> Vec<u8> {
    let stamp = |i| Time {
        sec: i as i32,
        nanosec: 0,
    };
    recording_with_times(format, content, at, stamp)
}

/// The stamp at `nanos` from the start of a recording.
fn stamp_at(nanos: i64) -> Time {
    let nanos = T0.strict_add_signed(nanos);
    Time {
        sec: (nanos / (1000 * MS)) as i32,
        nanosec: (nanos % (1000 * MS)) as u32,
    }
}

/// Nanoseconds from the start of a recording to a video frame.
fn at(index: u64) -> u64 {
    index * 1000 * MS / 30
}

/// Two seconds of `/imu` at 100 Hz and `/cmd_vel` at 10 Hz, and 60 messages on
/// `/camera/h264`, logged at `log` from the start.
fn recording_with_times(
    format: &str,
    content: impl Fn(u64) -> Content,
    log: impl Fn(u64) -> u64,
    stamp: impl Fn(u64) -> Time,
) -> Vec<u8> {
    let mut writer = Writer::new(Cursor::new(Vec::new())).unwrap();
    let schema = writer
        .add_schema("foxglove_msgs/msg/CompressedVideo", "ros2msg", VIDEO)
        .unwrap();
    let metadata = BTreeMap::new();
    let imu = writer.add_channel(0, "/imu", "json", &metadata).unwrap();
    let video = writer
        .add_channel(schema, "/camera/h264", "cdr", &metadata)
        .unwrap();
    let command = writer
        .add_channel(0, "/cmd_vel", "json", &metadata)
        .unwrap();

    let mut messages = Vec::new();
    for i in 0..IMU_SAMPLES {
        messages.push((T0 + i * 10 * MS, imu, b"{}".to_vec()));
        if i % 10 == 0 {
            messages.push((T0 + i * 10 * MS, command, b"{}".to_vec()));
        }
    }
    for i in 0..FRAMES {
        let last = match i == FRAMES - 1 {
            true => 0xEE,
            false => 0x55,
        };
        let mut nals = match content(i) {
            Content::KeyFrame => vec![0, 0, 0, 1, 0x67, 1, 0, 0, 1, 0x65],
            Content::Frame => vec![0, 0, 0, 1, 0x41],
            Content::ParameterSet => vec![0, 0, 0, 1, 0x67],
            Content::TwoFrames => vec![0, 0, 0, 1, 0x41, 0x80, i as u8 - 1, 0x55, 0, 0, 0, 1, 0x41],
        };
        nals.extend([0x80, i as u8, last]);
        let mut data = Vec::new();
        FoxgloveCompressedVideo::builder()
            .stamp(stamp(i))
            .frame_id("camera")
            .data(&nals)
            .format(format)
            .encode_into_vec(&mut data)
            .unwrap();
        messages.push((T0 + log(i), video, data));
    }
    messages.sort_by_key(|(time, ..)| *time);
    for (time, channel_id, data) in messages {
        let header = MessageHeader {
            channel_id,
            sequence: 0,
            log_time: time,
            publish_time: time,
        };
        writer.write_to_known_channel(&header, &data).unwrap();
    }
    writer.finish().unwrap();
    writer.into_inner().into_inner()
}

/// Builds a library from a C file of the tests.
fn build(dir: &Path, name: &str) -> PathBuf {
    let library = dir.join(format!("lib{name}.so"));
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/videostream");
    let built = Command::new("cc")
        .args(["-shared", "-fPIC", "-o"])
        .arg(&library)
        .arg(source.join(format!("{name}.c")))
        .arg("-ldl")
        .status()
        .unwrap();
    assert!(built.success());
    library
}

/// The program with a recording and the stand-in libraries.
struct Program {
    dir: PathBuf,
    command: Command,
}

impl Program {
    fn new(name: &str, recording: &[u8]) -> Self {
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let library = build(&dir, "stub");
        let devices = build(&dir, "devices");
        let file = dir.join("recording.mcap");
        fs::write(&file, recording).unwrap();

        let mut command = Command::new(env!("CARGO_BIN_EXE_edgefirst-replay"));
        command
            .env_clear()
            .env(
                "LD_LIBRARY_PATH",
                std::env::var_os("LD_LIBRARY_PATH").unwrap_or_default(),
            )
            .env("LD_PRELOAD", devices)
            .env("VIDEOSTREAM_LIBRARY", library)
            .env("STUB_LOG", dir.join("calls"))
            .env("STUB_DEVICES", "ced")
            .arg(file)
            .args(["--no-multicast-scouting", "--listen", "tcp/127.0.0.1:0"]);
        Self { dir, command }
    }

    fn run(&mut self, options: &[&str]) -> String {
        let output = self.command.args(options).output().unwrap();
        let log = String::from_utf8_lossy(&output.stdout).into_owned();
        assert!(output.status.success(), "{log}");
        log
    }

    /// Lines of the calls to the library that start with `call`.
    fn calls(&self, call: &str) -> Vec<String> {
        let calls = fs::read_to_string(self.dir.join("calls")).unwrap_or_default();
        let calls = calls.lines().filter(|line| line.starts_with(call));
        calls.map(str::to_owned).collect()
    }
}

/// A process that is killed when dropped.
struct Running(Child);

impl Drop for Running {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// What a session received from a program that replays in a loop.
struct Received {
    /// Age of the oldest `/imu` message of each loop.
    ages: Vec<Duration>,
    /// Longest time by which an `/imu` stamp is in the future.
    ahead: Duration,
    /// Number of `/camera/h264` messages.
    frames: u64,
    /// Index of the decoded pictures of each loop, and of the frame in that
    /// loop with the same stamp.
    pictures: Vec<Vec<(u64, u64)>>,
    log: String,
}

impl Program {
    /// Replays with `--restamp` to a session.
    fn start(&mut self) -> (Running, zenoh::Session) {
        let listen = || {
            let address = TcpListener::bind("127.0.0.1:0").and_then(|l| l.local_addr());
            let endpoint = format!("tcp/{}", address.unwrap());
            let mut config = Config::default();
            for (key, value) in [
                ("scouting/multicast/enabled", "false"),
                ("scouting/gossip/enabled", "false"),
                ("listen/endpoints", &format!("[\"{endpoint}\"]")),
            ] {
                config.insert_json5(key, value).unwrap();
            }
            let session = zenoh::open(config).wait();
            session.map(|session| (endpoint, session))
        };
        let mut opened = listen();
        for _ in 1..10 {
            if opened.is_ok() {
                break;
            }
            opened = listen();
        }
        let (endpoint, session) = opened.unwrap();
        let log = self.dir.join("log");
        self.command
            .args(["--restamp", "--connect", &endpoint])
            .stdout(fs::File::create(&log).unwrap());
        (Running(self.command.spawn().unwrap()), session)
    }

    /// Replays `loops` times with `--restamp`.
    fn run_loops(&mut self, loops: usize) -> Received {
        let (running, session) = self.start();
        let subscriber = session.declare_subscriber("**").wait().unwrap();
        let mut received = Received {
            ages: vec![Duration::ZERO; loops],
            ahead: Duration::ZERO,
            frames: 0,
            pictures: vec![],
            log: String::new(),
        };
        let mut stamps = vec![vec![]; loops];
        let mut pictures = vec![vec![]; loops];
        let mut imu = 0;
        while imu < loops * IMU_SAMPLES as usize {
            let sample = subscriber.recv_timeout(Duration::from_secs(10));
            let sample = sample.unwrap().expect("a sample within 10 s");
            let key = sample.key_expr().as_str();
            let current = imu / IMU_SAMPLES as usize;
            if key.ends_with("camera/h264") {
                let payload = sample.payload().to_bytes();
                let video = FoxgloveCompressedVideo::<&[u8]>::from_cdr(&payload).unwrap();
                stamps[current].push(video.stamp());
                received.frames += 1;
            } else if key.ends_with("camera/frame") {
                let payload = sample.payload().to_bytes();
                let picture = CameraFrame::<&[u8]>::from_cdr(&payload).unwrap();
                let index = picture.tensor().shape().nth(1).unwrap();
                pictures[current].push((index, picture.stamp()));
            } else {
                assert!(key.ends_with("/imu"), "{key}");
                let sent = sample.timestamp().unwrap().get_time().to_system_time();
                let age = SystemTime::now().duration_since(sent).unwrap_or_else(|e| {
                    received.ahead = received.ahead.max(e.duration());
                    Duration::ZERO
                });
                received.ages[current] = received.ages[current].max(age);
                imu += 1;
            }
        }
        drop(running);
        for (pictures, stamps) in pictures.iter().zip(&stamps) {
            let frame = |stamp: &Time| stamps.iter().position(|s| s == stamp).unwrap() as u64;
            let pictures = pictures.iter().map(|(index, stamp)| (*index, frame(stamp)));
            received.pictures.push(pictures.collect());
        }
        received.log = fs::read_to_string(self.dir.join("log")).unwrap();
        println!("oldest message of each loop: {:?}", received.ages);
        received
    }
}

const ON_TIME: Duration = Duration::from_millis(500);

/// The pictures of one loop with their own stamps, when the last `hold` stay
/// in the decoder.
fn pictures(hold: u64) -> Vec<(u64, u64)> {
    let indices = FIRST_KEY_FRAME..FRAMES - hold;
    indices.map(|i| (i, i)).collect()
}

#[test]
fn messages_are_on_time_in_every_loop_while_video_is_decoded() {
    const LOOPS: usize = 3;
    let mut program = Program::new("loops", &recording("h264", true));
    let received = program.run_loops(LOOPS);
    assert!(received.ages.iter().all(|age| *age < ON_TIME));
    assert!(received.ahead < Duration::from_millis(20));
    assert_eq!(received.frames, LOOPS as u64 * FRAMES);
    assert_eq!(received.pictures, vec![pictures(0); LOOPS]);

    assert_eq!(program.calls("create").len(), 1);
    let mut fed = program.calls("decode");
    fed.retain(|call| call != LEFTOVER);
    let per_loop = (FRAMES - FIRST_KEY_FRAME) as usize;
    assert!(fed.len() >= per_loop * LOOPS);
    for fed in fed.chunks(per_loop) {
        assert!(fed[0].starts_with("decode key"), "{fed:?}");
        assert!(!fed.iter().any(|call| call.contains("other")), "{fed:?}");
    }
}

#[test]
fn pictures_left_in_the_decoder_are_not_published_in_the_next_loop() {
    for hold in 1..=3 {
        let name = format!("held_{hold}");
        let mut program = Program::new(&name, &recording("h264", true));
        program.command.env("STUB_HOLD", hold.to_string());
        let received = program.run_loops(3);
        assert_eq!(received.pictures, vec![pictures(hold); 3]);
        assert_eq!(program.calls("create").len(), 1);
    }
}

#[test]
fn lost_pictures_do_not_shift_the_stamps_of_later_ones() {
    const HOLD: usize = 2;
    let skipped = 20..FIRST_KEY_FRAME + 30;
    for (name, setting, lost, sent) in [
        ("held_lossy", "STUB_LOSE", 20..21, 1),
        ("held_skips", "STUB_SKIP_FROM", skipped, HELD + 1),
    ] {
        let mut program = Program::new(name, &recording("h264", true));
        program.command.envs([("STUB_HOLD", "2"), (setting, "20")]);
        let received = program.run_loops(1);

        let kept = pictures_except(|index| lost.contains(&index));
        let returned = kept.len() - HOLD;
        assert_eq!(received.pictures[0].len(), returned);
        for (n, (index, stamp)) in received.pictures[0].iter().enumerate() {
            assert_eq!(*index, kept[n].0);
            let is_waiting = (lost.start - HOLD as u64..lost.start).contains(index);
            let late = if is_waiting { sent } else { 0 };
            assert_eq!(*stamp, index + late, "{name}");
        }
    }
}

#[test]
fn pictures_keep_their_stamps_when_a_loop_ends_near_a_key_frame() {
    for last_key_frame in FRAMES - 3..FRAMES {
        let video = recording_of("h264", |i| match i == last_key_frame {
            true => Content::KeyFrame,
            false => key_frame_every_second(i),
        });
        let mut program = Program::new(&format!("ends_{last_key_frame}"), &video);
        program
            .command
            .envs([("STUB_HOLD", "2"), ("STUB_READY_FIRST", "1")]);
        let received = program.run_loops(3);
        assert_eq!(received.pictures, vec![pictures(2); 3], "{last_key_frame}");
    }
}

#[test]
fn a_message_without_a_picture_does_not_shift_the_stamps() {
    let video = recording_of("h264", |i| match i {
        20 => Content::ParameterSet,
        _ => key_frame_every_second(i),
    });
    let mut program = Program::new("parameter_set", &video);
    program.command.env("STUB_HOLD", "2");
    let received = program.run_loops(2);
    let mut kept = pictures(2);
    kept.retain(|(index, _)| *index != 20);
    assert_eq!(received.pictures, vec![kept; 2]);
}

#[test]
fn a_picture_left_by_a_message_with_two_gets_no_stamp_of_the_loop_before() {
    let video = recording_of("h264", |i| match i {
        12 => Content::ParameterSet,
        59 => Content::TwoFrames,
        _ => key_frame_every_second(i),
    });
    let mut program = Program::new("two_pictures", &video);
    let received = program.run_loops(3);
    let mut expected = pictures(1);
    expected.push((FRAMES - 2, FRAMES - 1));
    assert_eq!(received.pictures, vec![expected; 3]);
}

#[test]
fn stamps_are_late_by_the_pictures_a_decoder_starts_to_hold() {
    let mut program = Program::new("holds_more", &recording("h264", true));
    program
        .command
        .envs([("STUB_HOLD", "2"), ("STUB_HOLD_MORE_FROM", "30")]);
    let received = program.run_loops(2);
    let late = |from: u64| {
        let pictures = pictures(3).into_iter();
        pictures.map(move |(i, stamp)| (i, stamp + u64::from(i >= from)))
    };
    let expected = [late(28).collect::<Vec<_>>(), late(0).collect()];
    assert_eq!(received.pictures, expected);
}

/// Time from the picture of a camera to its video message in a log.
const LATENCY: u64 = 20 * MS;

/// Longest age of a picture that is published at its stamp, on a busy machine.
const PROMPT: Duration = Duration::from_millis(30);

/// A picture that a session received.
struct Seen {
    index: u64,
    age: Duration,
    handle: i64,
    at: Instant,
    /// Whether its buffer was read in time.
    is_checked: bool,
}

impl Program {
    /// Receives `count` pictures, and checks that each one stays intact for
    /// `intact_for` after its stamp. At least half of them have to be checked
    /// in time.
    fn watch(&mut self, count: usize, intact_for: Duration) -> Vec<Seen> {
        let (running, session) = self.start();
        let samples = session.declare_subscriber("**").wait().unwrap();
        let checked = Mutex::new(Vec::new());
        let mut seen = Vec::new();
        std::thread::scope(|scope| {
            while seen.len() < count {
                let sample = samples.recv_timeout(Duration::from_secs(10));
                let sample = sample.unwrap().expect("a sample within 10 s");
                let key = sample.key_expr().as_str();
                assert!(!key.ends_with("cmd_vel"));
                if !key.ends_with("camera/frame") {
                    continue;
                }
                let payload = sample.payload().to_bytes();
                let picture = CameraFrame::<&[u8]>::from_cdr(&payload).unwrap();
                let index = picture.tensor().shape().nth(1).unwrap();
                let handle = picture.tensor().plane_at(0).unwrap().handle;
                let stamp = picture.stamp();
                let stamp = Duration::new(stamp.sec as u64, stamp.nanosec);
                let age = move || {
                    let now = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH);
                    now.unwrap().saturating_sub(stamp)
                };
                let position = seen.len();
                seen.push(Seen {
                    index,
                    age: age(),
                    handle,
                    at: Instant::now(),
                    is_checked: false,
                });
                let buffer = format!("/proc/{}/fd/{handle}", running.0.id());
                let checked = &checked;
                scope.spawn(move || {
                    std::thread::sleep(intact_for.saturating_sub(age()));
                    let content = fs::read(buffer);
                    if age() < intact_for + Duration::from_millis(5) {
                        assert_eq!(u64::from(content.unwrap()[0]), index);
                        checked.lock().unwrap().push(position);
                    }
                });
            }
        });
        for position in checked.into_inner().unwrap() {
            seen[position].is_checked = true;
        }
        assert_checked(&seen);
        seen
    }
}

/// The time that a model takes a picture to be intact when it counts `handles`
/// descriptors.
fn window(handles: u64) -> Duration {
    Duration::from_nanos(at(handles - 1) - at(1) / 4)
}

fn handles(seen: &[Seen]) -> usize {
    let handles: BTreeSet<_> = seen.iter().map(|seen| seen.handle).collect();
    handles.len()
}

fn indices(seen: &[Seen]) -> Vec<u64> {
    seen.iter().map(|seen| seen.index).collect()
}

/// Asserts that 95% of the pictures are published at their stamp.
fn assert_prompt(seen: &[Seen]) {
    let mut ages: Vec<_> = seen.iter().map(|seen| seen.age).collect();
    ages.sort_unstable();
    println!("ages: {ages:?}");
    assert!(ages[(ages.len() * 95).div_ceil(100) - 1] < PROMPT);
}

/// Asserts that the buffers of at least half of the pictures were read in time.
fn assert_checked(seen: &[Seen]) {
    let checked = seen.iter().filter(|seen| seen.is_checked).count();
    let count = seen.len();
    assert!(checked >= count / 2, "{checked} of {count} checked");
}

fn camera_recording(latency: u64, content: impl Fn(u64) -> Content) -> Vec<u8> {
    let stamp = |i| stamp_at(at(i) as i64 - latency as i64);
    recording_with_times("h264", content, at, stamp)
}

#[test]
fn pictures_are_published_at_their_stamp_and_stay_intact() {
    let video = camera_recording(LATENCY, key_frame_every_second);
    for (hold, backend, expected) in [(0, "", 4), (2, "", 4), (4, "", 4), (2, "hantro", 3)] {
        let mut program = Program::new(&format!("intact_{hold}{backend}"), &video);
        program.command.env("STUB_HOLD", hold.to_string());
        if !backend.is_empty() {
            program.command.env("VSL_CODEC_BACKEND", backend);
        }
        let per_loop = (FRAMES - FIRST_KEY_FRAME - hold) as usize;
        let seen = program.watch(2 * per_loop, window(expected));
        assert_prompt(&seen);
        assert!(seen[0].age < PROMPT && seen[per_loop].age < PROMPT);
        assert_eq!(seen[per_loop].index, FIRST_KEY_FRAME);
        assert_eq!(handles(&seen), expected as usize);
    }
}

#[test]
fn the_first_pictures_of_a_loop_are_published_at_their_stamp() {
    let video = camera_recording(300 * MS, |i| match i % 30 {
        0 => Content::KeyFrame,
        _ => Content::Frame,
    });
    let mut program = Program::new("first", &video);
    let seen = program.watch(FRAMES as usize + 20, window(4));
    assert_prompt(&seen[..10]);
    assert_prompt(&seen[FRAMES as usize..]);
    assert_prompt(&seen);
}

#[test]
fn a_decoder_that_needs_more_buffers_gets_kept_ones_back() {
    let video = camera_recording(LATENCY, key_frame_every_second);
    for (buffers, backend, most, kept) in [(3, "", 3, 2), (2, "", 3, 1), (2, "hantro", 2, 1)] {
        let mut program = Program::new(&format!("starved_{buffers}{backend}"), &video);
        if !backend.is_empty() {
            program.command.env("VSL_CODEC_BACKEND", backend);
        }
        program
            .command
            .envs([("STUB_HOLD", "2"), ("STUB_BUFFERS", &buffers.to_string())]);
        let seen = program.watch(100, window(kept + 1));
        let loops: Vec<_> = seen.chunk_by(|a, b| a.index < b.index).collect();
        assert!(loops.len() >= 3);
        for pictures in &loops[..2] {
            let expected = FIRST_KEY_FRAME..FIRST_KEY_FRAME + pictures.len() as u64;
            assert_eq!(indices(pictures), expected.collect::<Vec<_>>());
            assert!(pictures.len() as u64 >= FRAMES - FIRST_KEY_FRAME - 5);
        }
        assert_prompt(loops[1]);
        assert_eq!(handles(loops[1]), kept as usize + 1);
        let used = kept as usize + 1;
        let reduced = seen
            .windows(used + 1)
            .position(|w| w[0].handle == w[used].handle);
        assert_checked(&seen[reduced.unwrap()..][..20]);
        let log = fs::read_to_string(program.dir.join("log")).unwrap();
        assert_eq!(
            log.matches("needs more buffers").count(),
            most - kept as usize
        );
        assert_eq!(program.calls("create").len(), 1);
    }
}

#[test]
fn a_decoder_that_needs_more_buffers_gets_them_when_all_pictures_are_key_frames() {
    let video = camera_recording(LATENCY, |_| Content::KeyFrame);
    for (backend, buffers, used) in [("", "3", 3), ("hantro", "2", 2)] {
        let mut program = Program::new(&format!("starved_keys{backend}"), &video);
        if !backend.is_empty() {
            program.command.env("VSL_CODEC_BACKEND", backend);
        }
        program
            .command
            .envs([("STUB_HOLD", "2"), ("STUB_BUFFERS", buffers)]);
        let seen = program.watch(100, window(used));
        let last = &seen[60..];
        assert_prompt(last);
        assert_eq!(handles(last), used as usize);
        let log = fs::read_to_string(program.dir.join("log")).unwrap();
        assert_eq!(log.matches("needs more buffers").count(), 1);
    }
}

#[test]
fn lost_pictures_do_not_change_the_number_of_kept_buffers() {
    let mut program = Program::new("kept_lossy", &recording("h264", true));
    program
        .command
        .envs([("STUB_HOLD", "2"), ("STUB_SKIP_FROM", "20")]);
    let received = program.run_loops(3);
    assert_eq!(received.log.matches("needs more buffers").count(), 0);
}

#[test]
fn pictures_stay_intact_when_the_decoder_replaces_its_buffers() {
    let video = camera_recording(LATENCY, key_frame_every_second);
    let mut program = Program::new("resized", &video);
    program.command.env("STUB_RESIZE_AT", "30");
    let seen = program.watch(2 * (FRAMES - FIRST_KEY_FRAME) as usize, window(4));
    assert_prompt(&seen);
}

#[test]
fn a_replaced_decoder_is_stopped_before_it_gets_buffers_back() {
    let mut program = Program::new("stopped", &recording("h264", true));
    program.command.env("STUB_LOSE_EVERY", "3");
    program.run_loops(2);
    let calls = program.calls("");
    let released = calls.iter().position(|call| call.starts_with("release"));
    let before = &calls[..released.unwrap()];
    let last_decode = before.iter().rposition(|call| call.starts_with("decode"));
    let returned = &before[last_decode.unwrap() + 1..];
    assert!(returned.len() <= 1, "{returned:?}");
}

#[test]
fn pictures_after_a_long_gap_are_published_at_their_stamp() {
    let log = |i| at(i) + if i < 30 { 0 } else { 3000 * MS };
    let stamp = |i| stamp_at(log(i) as i64 - 100 * MS as i64);
    let video = recording_with_times("h264", key_frame_every_second, log, stamp);
    let mut program = Program::new("gap", &video);
    program.command.env("STUB_HOLD", "2");
    let seen = program.watch((FRAMES - FIRST_KEY_FRAME - 2) as usize, window(4));
    let (before, after) = seen.split_at(30 - FIRST_KEY_FRAME as usize);
    assert_eq!(after[0].index, 30);
    assert!(after[0].age < PROMPT, "{:?}", after[0].age);
    assert_prompt(&before[..before.len() - 2]);
    assert_prompt(after);
}

#[test]
fn a_message_logged_very_late_does_not_hold_up_the_next_pictures() {
    let log = |i| match i < 40 {
        true => at(i),
        false => at(i).max(at(40) + 2050 * MS),
    };
    let stamp = |i| stamp_at(at(i) as i64 - LATENCY as i64);
    let video = recording_with_times("h264", key_frame_every_second, log, stamp);
    let mut program = Program::new("late_message", &video);
    let seen = program.watch((FRAMES - FIRST_KEY_FRAME) as usize, window(4));
    assert!(seen.iter().all(|seen| seen.age < 5 * PROMPT));
    assert_prompt(&seen[43 - FIRST_KEY_FRAME as usize..]);
}

#[test]
fn stamps_out_of_order_do_not_hold_up_other_pictures() {
    let stamp = |i: u64| match i {
        25 => stamp_at(at(20) as i64),
        35 => stamp_at(at(36) as i64),
        _ => stamp_at(at(i) as i64 - LATENCY as i64),
    };
    let video = recording_with_times("h264", key_frame_every_second, at, stamp);
    let mut program = Program::new("disorder", &video);
    let mut seen = program.watch((FRAMES - FIRST_KEY_FRAME) as usize, window(3));
    assert_eq!(
        indices(&seen),
        (FIRST_KEY_FRAME..FRAMES).collect::<Vec<_>>()
    );
    seen.retain(|seen| ![25, 36].contains(&seen.index));
    assert_prompt(&seen);
}

#[test]
fn pictures_follow_the_replay_speed() {
    let video = camera_recording(LATENCY, key_frame_every_second);
    let mut program = Program::new("speed", &video);
    program.command.args(["--replay-speed", "2"]);
    let seen = program.watch((FRAMES - FIRST_KEY_FRAME) as usize, Duration::ZERO);
    let first = seen[0].at;
    let is_on_time = |seen: &&Seen| {
        let expected = Duration::from_nanos((at(seen.index) - at(FIRST_KEY_FRAME)) / 2);
        (seen.at - first).abs_diff(expected) < PROMPT
    };
    let on_time = seen.iter().filter(is_on_time).count();
    assert!(on_time * 100 >= seen.len() * 95, "{on_time} on time");
}

#[test]
fn a_decoder_that_fails_is_replaced_before_the_next_loop() {
    let mut program = Program::new("broken", &recording("h264", true));
    program.command.env("STUB_FAIL_AT", "11");
    let received = program.run_loops(3);
    assert!(received.ages.iter().all(|age| *age < ON_TIME));
    assert_eq!(received.frames, 3 * FRAMES);
    assert_eq!(received.pictures[0], pictures(0)[..10]);
    assert_eq!(received.pictures[1..], [pictures(0), pictures(0)]);
    assert_eq!(program.calls("create"), ["create /dev/video2 2"; 2]);
    assert_eq!(program.calls("release").len(), 1);
}

#[test]
fn a_decoder_that_could_not_be_opened_is_tried_again_in_the_next_loop() {
    let mut program = Program::new("late", &recording("h264", true));
    program.command.env("STUB_CREATE_FAILS", "1");
    let received = program.run_loops(2);
    assert!(received.ages.iter().all(|age| *age < ON_TIME));
    assert_eq!(received.pictures, [vec![], pictures(0)]);
    assert_eq!(program.calls("create"), ["create /dev/video2 2"; 2]);
    let errors = received.log.matches("Could not open video decoder");
    assert_eq!(errors.count(), 1);
}

#[test]
fn a_decoder_whose_calls_block_delays_one_loop_by_a_second() {
    let mut program = Program::new("blocked", &recording("h264", true));
    program
        .command
        .envs([("STUB_FAIL_AT", "11"), ("STUB_FAIL_MS", "100")]);
    let received = program.run_loops(2);
    assert!(received.ages[0] < Duration::from_millis(1600));
    assert!(received.ages[1] < ON_TIME);
    assert_eq!(received.pictures[1], pictures(0));
}

#[test]
fn a_decoder_that_returns_nothing_is_replaced_before_the_next_loop() {
    let mut program = Program::new("silent", &recording("h264", true));
    program.command.env("STUB_SILENT", "1");
    let received = program.run_loops(3);
    assert_eq!(received.frames, 3 * FRAMES);
    assert_eq!(received.pictures, [vec![], pictures(0), pictures(0)]);
    assert_eq!(program.calls("create").len(), 2);
    let first_decoder = fs::read_to_string(program.dir.join("calls")).unwrap();
    let first_decoder = first_decoder.split("release").next().unwrap();
    assert_eq!(
        first_decoder.matches("decode").count(),
        2 * (HELD as usize + 1)
    );
    assert_eq!(received.log.matches("returned no picture").count(), 1);
}

/// Most pictures that the V4L2 decoder of the library holds.
const HELD: u64 = 12;

/// The pictures of one loop without those that are lost.
fn pictures_except(is_lost: impl Fn(u64) -> bool) -> Vec<(u64, u64)> {
    let mut kept = pictures(0);
    kept.retain(|(index, _)| !is_lost(*index));
    kept
}

#[test]
fn a_decoder_that_loses_pictures_is_replaced_between_loops() {
    let mut program = Program::new("lossy", &recording("h264", true));
    program.command.env("STUB_LOSE", "20");
    program.command.args(["--replay-speed", "4"]);
    let received = program.run_loops(HELD as usize + 3);
    let kept = pictures_except(|index| index == 20);
    let mut expected: Vec<_> = (0..=HELD as usize).map(|n| kept[n..].to_vec()).collect();
    expected.extend([kept.clone(), kept[1..].to_vec()]);
    assert_eq!(received.pictures, expected);
    assert_eq!(program.calls("create").len(), 2);
}

#[test]
fn pictures_are_published_to_the_end_of_a_loop_when_many_are_lost() {
    let kept = pictures_except(|index| index % 3 == 0);
    assert!(pictures(0).len() - kept.len() > HELD as usize);
    for (name, options, loops) in [("many", &[][..], 2), ("many_once", &["--one-shot"], 1)] {
        let mut program = Program::new(name, &recording("h264", true));
        program.command.env("STUB_LOSE_EVERY", "3").args(options);
        let received = program.run_loops(loops);
        assert_eq!(received.pictures, vec![kept.clone(); loops]);
    }
}

#[test]
fn a_decoder_that_skips_to_a_key_frame_is_used_again_from_there() {
    let mut program = Program::new("skips", &recording("h264", true));
    program.command.env("STUB_SKIP_FROM", "20");
    let received = program.run_loops(2);
    let kept = pictures_except(|index| (20..FIRST_KEY_FRAME + 30).contains(&index));
    assert_eq!(received.pictures, vec![kept; 2]);
    assert_eq!(received.log.matches("No key frame").count(), 0);
}

const ONCE: [&str; 3] = ["--one-shot", "--replay-speed", "20"];

#[test]
fn video_without_a_key_frame_is_reported_once() {
    for (key_frames, warnings) in [(true, 0), (false, 1)] {
        let name = format!("key_frames_{key_frames}");
        let mut program = Program::new(&name, &recording("h264", key_frames));
        let log = program.run(&ONCE);
        assert_eq!(log.matches("No key frame").count(), warnings, "{log}");
    }
}

#[test]
fn a_decoder_that_stops_after_a_key_frame_does_not_report_a_missing_one() {
    let video = recording_of("h264", |i| match i {
        FIRST_KEY_FRAME => Content::KeyFrame,
        _ => Content::Frame,
    });
    let mut program = Program::new("stops", &video);
    program.command.env("STUB_SKIP_FROM", "20");
    let log = program.run(&ONCE);
    let waits = log.matches("waiting for the next key frame").count();
    assert_eq!(waits, 1, "{log}");
    assert_eq!(log.matches("No key frame").count(), 0, "{log}");
}

#[test]
fn a_named_decoder_device_is_used() {
    let mut program = Program::new("named", &recording("h264", true));
    program.command.env(DEVICE, "/dev/video77");
    program.run(&ONCE);
    assert_eq!(program.calls("create"), ["create /dev/video77 2"]);
    assert_eq!(program.calls("release").len(), 1);
    assert!(program.calls("device").is_empty());
}

#[test]
fn the_library_is_given_the_decoder_that_was_found() {
    for (name, device) in [("unset", None), ("empty", Some(""))] {
        let mut program = Program::new(name, &recording("h264", true));
        if let Some(device) = device {
            program.command.env(DEVICE, device);
        }
        program.run(&ONCE);
        assert_eq!(program.calls("create"), ["create /dev/video2 2"]);
        let requests = [
            "device 0 QUERYCAP",
            "device 1 QUERYCAP",
            "device 1 ENUM_FMT",
            "device 1 ENUM_FMT",
            "device 2 QUERYCAP",
            "device 2 ENUM_FMT",
        ];
        assert_eq!(program.calls("device"), requests);
    }
}

#[test]
fn the_hantro_library_is_used_when_the_environment_names_it() {
    let mut program = Program::new("hantro", &recording("h264", true));
    program.command.env("VSL_CODEC_BACKEND", "Hantro");
    program.run(&ONCE);
    assert_eq!(program.calls("create"), ["create - 1"]);
    assert!(program.calls("device").is_empty());
}

#[test]
fn the_library_does_not_search_when_no_decoder_is_found() {
    for (name, device) in [("none", None), ("none_empty", Some(""))] {
        let mut program = Program::new(name, &recording("h264", true));
        program.command.env("STUB_DEVICES", "ce");
        if let Some(device) = device {
            program.command.env(DEVICE, device);
        }
        program.run(&ONCE);
        assert_eq!(program.calls("create"), ["create - 1"]);
    }
}

#[test]
fn a_replay_without_h264_touches_no_video_device() {
    let h264 = recording("h264", true);
    let h265 = recording("h265", true);
    for (name, recording, options) in [
        (
            "not_selected",
            &h264,
            &["--ignore-topics", "camera/h264"][..],
        ),
        ("other_format", &h265, &[]),
        ("listed", &h264, &["--list"]),
    ] {
        let mut program = Program::new(name, recording);
        program.run(&[&ONCE, options].concat());
        assert!(program.calls("").is_empty());
    }
}

#[test]
fn a_decoder_that_cannot_be_opened_is_reported_once() {
    let mut program = Program::new("fails", &recording("h264", true));
    program.command.env("STUB_CREATE_FAILS", "9");
    let log = program.run(&ONCE);
    assert_eq!(log.matches("Could not open video decoder").count(), 1);
    assert_eq!(program.calls("create").len(), 1);
}
