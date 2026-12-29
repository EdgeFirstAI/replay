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
    io::Cursor,
    path::Path,
    process::{Command, Output},
};

const HOST_RECORD: &str = "recording_host";

/// Metadata records that name the host `unit-7` with the given topic prefix.
fn host_record(topic_prefix: &str) -> Metadata {
    let values = [("hostname", "unit-7"), ("topic_prefix", topic_prefix)];
    Metadata {
        name: HOST_RECORD.into(),
        metadata: values.map(|(k, v)| (k.into(), v.into())).into(),
    }
}

/// A recording with `before`, one message on each of `topics`, and `after`.
fn recording(before: &[Metadata], topics: &[&str], after: &[Metadata]) -> Vec<u8> {
    let mut writer = Writer::new(Cursor::new(Vec::new())).unwrap();
    for record in before {
        writer.write_metadata(record).unwrap();
    }
    for topic in topics {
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
    }
    for record in after {
        writer.write_metadata(record).unwrap();
    }
    writer.finish().unwrap();
    writer.into_inner().into_inner()
}

/// Replays a recording with one message on `topic`.
fn replay(name: &str, topic: &str, options: &[&str]) -> (Output, String) {
    replay_data(name, &recording(&[], &[topic], &[]), options)
}

/// Replays `data` once, where no `systemctl` can be found.
fn replay_data(name: &str, data: &[u8], options: &[&str]) -> (Output, String) {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    fs::create_dir_all(&dir).unwrap();
    let path = dir.join("recording.mcap");
    fs::write(&path, data).unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_edgefirst-replay"))
        .env_clear()
        .env("PATH", &dir)
        .env(
            "LD_LIBRARY_PATH",
            std::env::var_os("LD_LIBRARY_PATH").unwrap_or_default(),
        )
        .arg(&path)
        .args(options)
        .args(["--one-shot", "--no-multicast-scouting"])
        .args(["--listen", "tcp/127.0.0.1:0"])
        .output()
        .unwrap();
    let log = String::from_utf8_lossy(&output.stdout).into_owned();
    (output, log)
}

#[test]
fn replay_fails_when_a_service_cannot_be_stopped() {
    let (output, log) = replay("service", "/camera/info", &["--system"]);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("Could not stop camera"), "{log}");
    assert!(!log.contains("Replaying MCAP file"), "{log}");
}

#[test]
fn replay_fails_when_nothing_was_selected() {
    let (output, log) = replay("nothing", "/cmd_vel", &[]);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("nothing was selected to publish"), "{log}");
}

#[test]
fn replay_fails_when_the_file_cannot_be_opened() {
    let output = Command::new(env!("CARGO_BIN_EXE_edgefirst-replay"))
        .arg(Path::new(env!("CARGO_TARGET_TMPDIR")).join("missing.mcap"))
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
}

fn assert_nothing_selected((output, log): (Output, String)) {
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("nothing was selected to publish"), "{log}");
}

/// Checks that replay and `--list` stop because of the record of the host.
fn assert_unusable(name: &str, data: &[u8], reason: &str) {
    assert_stops(name, data, &[], reason);
}

/// Checks that replay and `--list` stop before a Zenoh session is opened.
fn assert_stops(name: &str, data: &[u8], options: &[&str], reason: &str) {
    for options in [options, &[options, &["--list"]].concat()] {
        let (output, log) = replay_data(name, data, options);
        assert_eq!(output.status.code(), Some(1), "{options:?}: {log}");
        assert!(log.contains(reason), "{options:?}: {log}");
        assert!(!log.contains("zenoh"), "{options:?}: {log}");
    }
}

#[test]
fn commands_behind_a_recorded_hostname_are_held_back() {
    let data = recording(&[host_record("/unit-7")], &["/unit-7/cmd_vel"], &[]);
    assert_nothing_selected(replay_data("prefix", &data, &[]));
}

#[test]
fn a_wrong_hostname_does_not_release_a_command() {
    let options = ["--recorded-hostname", "controller"];
    assert_nothing_selected(replay("wrong", "/controller/stop", &options));

    let data = recording(&[host_record("/unit-7")], &["/unit-7/cmd_vel"], &[]);
    let options = ["--recorded-hostname", "unit-8"];
    assert_nothing_selected(replay_data("leftover", &data, &options));
}

#[test]
fn services_behind_a_recorded_hostname_are_stopped() {
    let data = recording(&[host_record("/unit-7")], &["/unit-7/camera/info"], &[]);
    let (output, log) = replay_data("system", &data, &["--system"]);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("Could not stop camera"), "{log}");
}

#[test]
fn a_malformed_record_of_the_host_is_an_error() {
    let data = recording(&[host_record("unit-7")], &["/unit-7/imu"], &[]);
    assert_unusable("malformed", &data, "topic_prefix");
}

#[test]
fn records_of_the_host_that_differ_are_an_error() {
    let data = recording(
        &[host_record("")],
        &["/unit-7/imu"],
        &[host_record("/unit-7")],
    );
    assert_unusable("differ", &data, "differ");
}

#[test]
fn a_damaged_record_of_the_host_is_an_error() {
    let mut data = recording(&[host_record("/unit-7")], &["/unit-7/imu"], &[]);
    let value = b"/unit-7";
    let at = data.windows(value.len()).position(|w| w == value).unwrap();
    data[at + 1] = 0xff;
    assert_unusable("damaged", &data, "could not be read");
}

#[test]
fn topics_are_listed_without_the_recorded_hostname() {
    let data = recording(&[host_record("/unit-7")], &["/unit-7/camera/info"], &[]);
    let (output, log) = replay_data("list", &data, &["--list"]);
    assert!(output.status.success(), "{log}");
    assert!(log.lines().any(|line| line == "/camera/info"), "{log}");
}

#[test]
fn a_file_cut_off_by_a_power_loss_is_still_read() {
    let data = recording(&[host_record("/unit-7")], &["/unit-7/cmd_vel"], &[]);
    let find = |bytes: &[u8]| data.windows(bytes.len()).position(|w| w == bytes).unwrap();
    for (name, end) in [
        ("cut_before", find(HOST_RECORD.as_bytes()) - 13),
        ("cut_inside", find(b"topic_prefix")),
        ("cut_after", find(b"/unit-7/cmd_vel") + 200),
    ] {
        let (_, log) = replay_data(name, &data[..end], &["--list"]);
        assert!(!log.contains("could not be read"), "{name}: {log}");
        assert_nothing_selected(replay_data(name, &data[..end], &[]));
    }
}

#[test]
fn a_hostname_that_gives_two_topics_one_name_is_an_error() {
    let topics = ["/controller/status", "/status"];
    let options = ["--recorded-hostname", "controller"];
    let data = recording(&[], &topics, &[]);
    let reason = "publish both /controller/status and /status as status";
    assert_stops("clash_option", &data, &options, reason);

    let topics = ["/unit-7/imu", "/imu"];
    let data = recording(&[host_record("/unit-7")], &topics, &[]);
    let reason = "publish both /imu and /unit-7/imu as imu";
    assert_stops("clash_record", &data, &[], reason);
}

#[test]
fn the_option_is_ignored_when_the_recording_names_its_host() {
    let data = recording(&[host_record("")], &["/controller/status", "/status"], &[]);
    let options = ["--list", "--recorded-hostname", "controller"];
    let (output, log) = replay_data("ignored", &data, &options);
    assert!(output.status.success(), "{log}");
    assert!(
        log.contains("Ignoring --recorded-hostname controller"),
        "{log}"
    );
    for topic in ["/controller/status", "/status"] {
        assert!(log.lines().any(|line| line == topic), "{log}");
    }
}
