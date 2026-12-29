// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Use of the H.264 decoder by the program, with a stand-in for
//! libvideostream.

use edgefirst_schemas::{builtin_interfaces::Time, foxglove_msgs::FoxgloveCompressedVideo};
use mcap::{records::MessageHeader, Writer};
use std::{
    collections::BTreeMap,
    fs,
    io::Cursor,
    net::TcpListener,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    time::{Duration, SystemTime},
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

/// Two seconds of `/imu` at 100 Hz and `/camera/h264` at 30 Hz.
fn recording(format: &str) -> Vec<u8> {
    let mut writer = Writer::new(Cursor::new(Vec::new())).unwrap();
    let schema = writer
        .add_schema("foxglove_msgs/msg/CompressedVideo", "ros2msg", b"")
        .unwrap();
    let metadata = BTreeMap::new();
    let imu = writer.add_channel(0, "/imu", "json", &metadata).unwrap();
    let video = writer
        .add_channel(schema, "/camera/h264", "cdr", &metadata)
        .unwrap();

    let mut messages = Vec::new();
    for i in 0..IMU_SAMPLES {
        messages.push((T0 + i * 10 * MS, imu, b"{}".to_vec()));
    }
    for i in 0..FRAMES {
        let nal_type = match i % 30 == FIRST_KEY_FRAME {
            true => 0x67,
            false => 0x41,
        };
        let last = match i == FRAMES - 1 {
            true => 0xEE,
            false => 0x55,
        };
        let mut data = Vec::new();
        FoxgloveCompressedVideo::builder()
            .stamp(Time { sec: 1, nanosec: 0 })
            .frame_id("camera")
            .data(&[0, 0, 0, 1, nal_type, 1, 2, last])
            .format(format)
            .encode_into_vec(&mut data)
            .unwrap();
        messages.push((T0 + i * 1000 * MS / 30, video, data));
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

/// The program with a recording and the stand-in library.
struct Program {
    dir: PathBuf,
    command: Command,
}

impl Program {
    fn new(name: &str, format: &str) -> Self {
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let library = dir.join("libvideostream.so");
        let built = Command::new("cc")
            .args(["-shared", "-fPIC", "-o"])
            .arg(&library)
            .arg(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/tests/videostream/stub.c"
            ))
            .status()
            .unwrap();
        assert!(built.success());
        let file = dir.join("recording.mcap");
        fs::write(&file, recording(format)).unwrap();

        let mut command = Command::new(env!("CARGO_BIN_EXE_edgefirst-replay"));
        command
            .env_remove(DEVICE)
            .env("VIDEOSTREAM_LIBRARY", library)
            .env("STUB_LOG", dir.join("calls"))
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

#[test]
fn messages_are_on_time_in_every_loop_while_video_is_decoded() {
    let port = TcpListener::bind("127.0.0.1:0")
        .and_then(|l| l.local_addr())
        .unwrap()
        .port();
    let endpoint = format!("tcp/127.0.0.1:{port}");
    let mut config = Config::default();
    for (key, value) in [
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
        ("listen/endpoints", &format!("[\"{endpoint}\"]")),
    ] {
        config.insert_json5(key, value).unwrap();
    }
    let session = zenoh::open(config).wait().unwrap();
    let subscriber = session.declare_subscriber("**").wait().unwrap();

    const LOOPS: u64 = 3;
    let mut program = Program::new("loops", "h264");
    let options = ["--restamp", "--connect", &endpoint];
    let child = program.command.args(options).stdout(Stdio::null()).spawn();
    let running = Running(child.unwrap());
    let mut ages = Vec::new();
    let mut frames = 0;
    while (ages.len() as u64) < LOOPS * IMU_SAMPLES {
        let sample = subscriber.recv_timeout(Duration::from_secs(10));
        let sample = sample.unwrap().expect("a sample within 10 s");
        if sample.key_expr().as_str().ends_with("camera/h264") {
            frames += 1;
            continue;
        }
        let sent = sample.timestamp().unwrap().get_time().to_system_time();
        ages.push(SystemTime::now().duration_since(sent).unwrap_or_default());
    }
    drop(running);

    for (i, ages) in ages.chunks(IMU_SAMPLES as usize).enumerate() {
        let oldest = ages.iter().max().unwrap();
        println!("loop {i}: oldest sample {oldest:?}");
    }
    let oldest = ages.iter().max().unwrap();
    assert!(*oldest < Duration::from_millis(500), "{oldest:?}");
    assert_eq!(frames, LOOPS * FRAMES);

    assert_eq!(program.calls("create").len(), 1);
    let mut fed = program.calls("decode");
    fed.retain(|call| call != LEFTOVER);
    let per_loop = (FRAMES - FIRST_KEY_FRAME) as usize;
    assert!(fed.len() > per_loop * (LOOPS as usize - 1));
    for fed in fed.chunks(per_loop) {
        assert_eq!(fed[0], "decode key 8");
        assert!(!fed.iter().any(|call| call.contains("other")), "{fed:?}");
    }
}

#[test]
fn a_named_decoder_device_is_used() {
    let mut program = Program::new("named", "h264");
    program.command.env(DEVICE, "/dev/video77");
    program.run(&["--one-shot", "--replay-speed", "20"]);
    assert_eq!(program.calls("create"), ["create /dev/video77 0"]);
    assert_eq!(program.calls("release").len(), 1);
}

#[test]
fn the_library_never_searches_for_a_decoder() {
    for (name, device) in [("unset", None), ("empty", Some(""))] {
        let mut program = Program::new(name, "h264");
        if let Some(device) = device {
            program.command.env(DEVICE, device);
        }
        program.run(&["--one-shot", "--replay-speed", "20"]);
        let created = program.calls("create");
        let hantro = created == ["create - 1"];
        let found = created.len() == 1 && created[0].starts_with("create /dev/video");
        assert!(hantro || found, "{created:?}");
    }
}

#[test]
fn a_replay_without_h264_opens_no_decoder() {
    for (name, format, options) in [
        ("not_selected", "h264", &["--ignore-topics", "camera/h264"]),
        ("other_format", "h265", &["--ignore-topics", "camera/jpeg"]),
    ] {
        let mut program = Program::new(name, format);
        program.run(&[&["--one-shot", "--replay-speed", "20"], &options[..]].concat());
        assert!(program.calls("").is_empty());
    }
    let mut program = Program::new("listed", "h264");
    program.run(&["--list"]);
    assert!(program.calls("").is_empty());
}

#[test]
fn a_decoder_that_cannot_be_opened_is_reported_once() {
    let mut program = Program::new("fails", "h264");
    program.command.env("STUB_FAILS", "1");
    let log = program.run(&["--one-shot", "--replay-speed", "20"]);
    assert_eq!(log.matches("Could not open video decoder").count(), 1);
    assert_eq!(program.calls("create").len(), 1);
}
