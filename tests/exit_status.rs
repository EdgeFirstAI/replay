// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Exit status of the program when nothing can be replayed.

use mcap::{
    records::{MessageHeader, Metadata},
    Writer,
};
use std::{
    collections::BTreeMap,
    fs,
    path::Path,
    process::{Command, Output},
};

fn replay(name: &str, topic: &str, options: &[&str]) -> (Output, String) {
    replay_from(name, None, topic, options)
}

/// Replays a recording with one message on `topic` and a record of its host
/// with the given topic prefix, where no `systemctl` can be found.
fn replay_from(
    name: &str,
    topic_prefix: Option<&str>,
    topic: &str,
    options: &[&str],
) -> (Output, String) {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    fs::create_dir_all(&dir).unwrap();
    let recording = dir.join("recording.mcap");
    let mut writer = Writer::new(fs::File::create(&recording).unwrap()).unwrap();
    if let Some(prefix) = topic_prefix {
        let values = [("hostname", "unit-7"), ("topic_prefix", prefix)];
        let metadata = Metadata {
            name: "recording_host".into(),
            metadata: values.map(|(k, v)| (k.into(), v.into())).into(),
        };
        writer.write_metadata(&metadata).unwrap();
    }
    let channel_id = writer
        .add_channel(0, topic, "json", &BTreeMap::new())
        .unwrap();
    let header = MessageHeader {
        channel_id,
        sequence: 0,
        log_time: 1,
        publish_time: 1,
    };
    writer.write_to_known_channel(&header, b"{}").unwrap();
    writer.finish().unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_edgefirst-replay"))
        .env_clear()
        .env("PATH", &dir)
        .env(
            "LD_LIBRARY_PATH",
            std::env::var_os("LD_LIBRARY_PATH").unwrap_or_default(),
        )
        .arg(&recording)
        .args(options)
        .args(["--no-multicast-scouting", "--listen", "tcp/127.0.0.1:0"])
        .output()
        .unwrap();
    let log = String::from_utf8_lossy(&output.stdout).into_owned();
    (output, log)
}

#[test]
fn replay_fails_when_a_service_cannot_be_stopped() {
    let (output, log) = replay("service", "/camera/info", &["--system", "--one-shot"]);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("Could not stop camera"), "{log}");
    assert!(!log.contains("Replaying MCAP file"), "{log}");
}

#[test]
fn replay_fails_when_nothing_was_selected() {
    for options in [&[][..], &["--one-shot"]] {
        let (output, log) = replay("nothing", "/cmd_vel", options);
        assert_eq!(output.status.code(), Some(1), "{log}");
        assert!(log.contains("nothing was selected to publish"), "{log}");
    }
}

#[test]
fn replay_fails_when_the_file_cannot_be_opened() {
    let output = Command::new(env!("CARGO_BIN_EXE_edgefirst-replay"))
        .arg(Path::new(env!("CARGO_TARGET_TMPDIR")).join("missing.mcap"))
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
}

#[test]
fn commands_behind_a_recorded_hostname_are_held_back() {
    let options = ["--one-shot"];
    let (output, log) = replay_from("prefix", Some("/unit-7"), "/unit-7/cmd_vel", &options);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("nothing was selected to publish"), "{log}");
}

#[test]
fn replay_fails_when_the_record_of_the_host_is_malformed() {
    let options = ["--one-shot"];
    let (output, log) = replay_from("malformed", Some("unit-7"), "/unit-7/imu", &options);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("topic_prefix"), "{log}");
    assert!(!log.contains("Replaying MCAP file"), "{log}");
}

#[test]
fn topics_are_listed_without_the_recorded_hostname() {
    let (output, log) = replay_from("list", Some("/unit-7"), "/unit-7/camera/info", &["--list"]);
    assert!(output.status.success(), "{log}");
    assert!(log.lines().any(|line| line == "/camera/info"), "{log}");
}
