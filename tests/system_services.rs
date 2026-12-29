// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Runs the program with `--system` where no `systemctl` can be found.

use mcap::{records::MessageHeader, Writer};
use std::{collections::BTreeMap, fs, path::Path, process::Command};

#[test]
fn replay_ends_when_a_service_cannot_be_stopped() {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("system_services");
    fs::create_dir_all(&dir).unwrap();
    let recording = dir.join("camera.mcap");
    let mut writer = Writer::new(fs::File::create(&recording).unwrap()).unwrap();
    let channel_id = writer
        .add_channel(0, "/camera/info", "json", &BTreeMap::new())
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
        .args(["--system", "--one-shot", "--no-multicast-scouting"])
        .args(["--listen", "tcp/127.0.0.1:0"])
        .output()
        .unwrap();
    let log = String::from_utf8_lossy(&output.stdout);
    assert_eq!(output.status.code(), Some(1), "{log}");
    assert!(log.contains("Could not stop camera"), "{log}");
    assert!(!log.contains("Replaying MCAP file"), "{log}");
}
