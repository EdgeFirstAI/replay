// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Exit status of the program when nothing can be replayed.

use mcap::{records::MessageHeader, Writer};
use std::{
    collections::BTreeMap,
    fs,
    path::Path,
    process::{Command, Output},
};

/// Replays a recording with one message on `topic`, where no `systemctl` can
/// be found.
fn replay(name: &str, topic: &str, options: &[&str]) -> (Output, String) {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    fs::create_dir_all(&dir).unwrap();
    let recording = dir.join(format!("{name}.mcap"));
    let mut writer = Writer::new(fs::File::create(&recording).unwrap()).unwrap();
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
fn commands_in_a_file_named_after_its_hostname_are_held_back() {
    let name = "unit-7_2026_05_04_10_20_30";
    let (output, log) = replay(name, "/unit-7/cmd_vel", &["--one-shot"]);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(
        log.contains("Removing the recorded hostname unit-7"),
        "{log}"
    );
    assert!(log.contains("nothing was selected to publish"), "{log}");
}

#[test]
fn topics_are_listed_without_the_recorded_hostname() {
    let name = "unit-8_2026_05_04_10_20_30";
    let (output, log) = replay(name, "/unit-8/camera/info", &["--list"]);
    assert!(output.status.success(), "{log}");
    assert!(log.lines().any(|line| line == "/camera/info"), "{log}");
}
