// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Synthetic recordings and loopback Zenoh sessions for the tests.

use edgefirst_schemas::foxglove_msgs::FoxgloveCompressedVideo;
use mcap::{
    records::{MessageHeader, Metadata},
    Channel, Schema, WriteOptions, Writer,
};
use std::{
    borrow::Cow,
    cell::RefCell,
    collections::BTreeMap,
    io::Cursor,
    net::TcpListener,
    sync::{Arc, Once},
    time::{Duration, Instant},
};
use zenoh::{
    handlers::FifoChannelHandler, pubsub::Subscriber, sample::Sample, Config, Session, Wait,
};

pub const MS: u64 = 1_000_000;
pub const SEC: u64 = 1_000_000_000;
/// Log time of the first message of the synthetic recordings.
pub const T0: u64 = 1_700_000_000 * SEC;

pub const HEADER_DEFINITION: &str = "===\nMSG: std_msgs/Header\n\
     builtin_interfaces/Time stamp\nstring frame_id\n";

/// An MCAP file written in memory.
pub struct Recording {
    out: Writer<Cursor<Vec<u8>>>,
}

impl Recording {
    pub fn new() -> Self {
        Self {
            out: WriteOptions::new()
                .compression(None)
                .create(Cursor::new(Vec::new()))
                .unwrap(),
        }
    }

    pub fn message(&mut self, channel_id: u16, log_time: u64, publish_time: u64, data: &[u8]) {
        let header = MessageHeader {
            channel_id,
            sequence: 0,
            log_time,
            publish_time,
        };
        self.out.write_to_known_channel(&header, data).unwrap();
    }

    pub fn json(&mut self, topic: &str, log_time: u64, text: &str) {
        let id = self
            .out
            .add_channel(0, topic, "json", &BTreeMap::new())
            .unwrap();
        self.message(id, log_time, log_time, text.as_bytes());
    }

    /// A `CompressedVideo` message without video data.
    pub fn video(&mut self, topic: &str, log_time: u64, format: &str) {
        let schema = self
            .out
            .add_schema("foxglove_msgs/msg/CompressedVideo", "ros2msg", b"")
            .unwrap();
        let id = self
            .out
            .add_channel(schema, topic, "cdr", &BTreeMap::new())
            .unwrap();
        let mut data = Vec::new();
        FoxgloveCompressedVideo::builder()
            .format(format)
            .encode_into_vec(&mut data)
            .unwrap();
        self.message(id, log_time, log_time, &data);
    }

    /// A CDR channel whose messages hold a header with a stamp.
    pub fn stamped_channel(&mut self, topic: &str) -> u16 {
        let definition = format!("std_msgs/Header header\n{HEADER_DEFINITION}");
        let schema = self
            .out
            .add_schema("test_msgs/msg/Stamped", "ros2msg", definition.as_bytes())
            .unwrap();
        self.out
            .add_channel(schema, topic, "cdr", &BTreeMap::new())
            .unwrap()
    }

    pub fn metadata(&mut self, metadata: Metadata) {
        self.out.write_metadata(&metadata).unwrap();
    }

    pub fn finish(mut self) -> Vec<u8> {
        self.out.finish().unwrap();
        self.out.into_inner().into_inner()
    }

    /// The file as it is before its summary and end are written.
    pub fn truncated(mut self) -> Vec<u8> {
        self.out.flush().unwrap();
        self.out.into_inner().into_inner()
    }
}

/// CDR bytes of a message on a [`Recording::stamped_channel`].
pub fn stamped(nanos: u64) -> Vec<u8> {
    let mut data = vec![0, 1, 0, 0];
    data.extend(((nanos / SEC) as u32).to_le_bytes());
    data.extend(((nanos % SEC) as u32).to_le_bytes());
    data.extend([1, 0, 0, 0, 0]);
    data
}

/// Stamp of a message made by [`stamped`].
pub fn stamp_of(data: &[u8]) -> u64 {
    let word = |at: usize| u64::from(u32::from_le_bytes(data[at..at + 4].try_into().unwrap()));
    word(4) * SEC + word(8)
}

pub fn clock_step_metadata(before: u64, step: i64) -> Metadata {
    let after = before.checked_add_signed(step).unwrap();
    let values = [
        ("log_time_before", before.to_string()),
        ("log_time_after", after.to_string()),
        ("step_ns", step.to_string()),
        ("monotonic_ns", "1".to_string()),
    ];
    Metadata {
        name: "clock_step".into(),
        metadata: values.map(|(k, v)| (k.to_string(), v)).into(),
    }
}

pub fn metadata(name: &str, values: &[(&str, &str)]) -> Metadata {
    Metadata {
        name: name.into(),
        metadata: values
            .iter()
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect(),
    }
}

pub fn recording_host(hostname: &str, topic_prefix: &str) -> Metadata {
    let values = [("hostname", hostname), ("topic_prefix", topic_prefix)];
    metadata("recording_host", &values)
}

pub fn channel(topic: &str, schema: &str, definition: &str) -> Channel<'static> {
    channel_with_schema_id(1, topic, schema, definition)
}

pub fn channel_with_schema_id(
    id: u16,
    topic: &str,
    schema: &str,
    definition: &str,
) -> Channel<'static> {
    Channel {
        id: 1,
        topic: topic.into(),
        schema: Some(Arc::new(Schema {
            id,
            name: schema.into(),
            encoding: "ros2msg".into(),
            data: Cow::Owned(definition.as_bytes().to_vec()),
        })),
        message_encoding: "cdr".into(),
        metadata: BTreeMap::new(),
    }
}

thread_local! {
    static LOGGED: RefCell<Vec<(log::Level, String)>> = const { RefCell::new(Vec::new()) };
}

struct CaptureLog;

impl log::Log for CaptureLog {
    fn enabled(&self, metadata: &log::Metadata) -> bool {
        metadata.level() <= log::Level::Info
    }

    fn log(&self, record: &log::Record) {
        if self.enabled(record.metadata()) {
            LOGGED.with_borrow_mut(|l| l.push((record.level(), record.args().to_string())));
        }
    }

    fn flush(&self) {}
}

/// Runs `check` and returns the warnings logged on this thread meanwhile.
pub fn warnings(check: impl FnOnce()) -> Vec<String> {
    logged(check)
        .into_iter()
        .filter(|(level, _)| *level == log::Level::Warn)
        .map(|(_, message)| message)
        .collect()
}

/// Runs `check` and returns what is logged on this thread meanwhile, at the
/// info level and above.
pub fn logged(check: impl FnOnce()) -> Vec<(log::Level, String)> {
    static INSTALL: Once = Once::new();
    INSTALL.call_once(|| {
        log::set_logger(&CaptureLog).unwrap();
        log::set_max_level(log::LevelFilter::Info);
    });
    LOGGED.take();
    check();
    LOGGED.take()
}

/// Two sessions connected over the loopback interface only.
pub struct Loopback {
    /// Session in the namespace `unit`.
    pub replay: Session,
    /// Session without a namespace.
    pub observer: Session,
}

impl Loopback {
    pub fn open() -> Self {
        let open = |settings: &[(&str, &str)]| {
            let mut config = Config::default();
            let isolated = [
                ("scouting/multicast/enabled", "false"),
                ("scouting/gossip/enabled", "false"),
            ];
            for (key, value) in isolated.iter().chain(settings) {
                config.insert_json5(key, value).unwrap();
            }
            zenoh::open(config).wait()
        };
        let listen = || {
            let address = TcpListener::bind("127.0.0.1:0").and_then(|l| l.local_addr());
            let endpoint = format!("[\"tcp/{}\"]", address.unwrap());
            let session = open(&[("listen/endpoints", &endpoint), ("namespace", "\"unit\"")]);
            session.map(|session| (endpoint, session))
        };
        let mut opened = listen();
        for _ in 1..10 {
            if opened.is_ok() {
                break;
            }
            opened = listen();
        }
        let (endpoint, replay) = opened.unwrap();
        let observer =
            open(&[("listen/endpoints", "[]"), ("connect/endpoints", &endpoint)]).unwrap();
        Self { replay, observer }
    }

    /// Subscribes the observer to everything and waits until it receives.
    pub fn observe(&self) -> Subscriber<FifoChannelHandler<Sample>> {
        const PROBE: &str = "probe";
        let subscriber = self.observer.declare_subscriber("**").wait().unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            assert!(Instant::now() < deadline, "the sessions did not connect");
            self.replay.put(PROBE, "").wait().unwrap();
            if let Ok(Some(_)) = subscriber.recv_timeout(Duration::from_millis(50)) {
                break;
            }
        }
        while let Ok(Some(_)) = subscriber.recv_timeout(Duration::from_millis(200)) {}
        subscriber
    }
}
