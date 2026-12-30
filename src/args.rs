// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! CLI argument parsing and Zenoh configuration.

use crate::topics::{publish_key, relative, COMMAND_TOPICS};
use clap::{CommandFactory, Parser};
use log::warn;
use serde_json::json;
use std::path::PathBuf;
use tracing::level_filters::LevelFilter;
use zenoh::{config::WhatAmI, key_expr::OwnedKeyExpr, Config};

/// Environment variables whose empty value is kept.
pub const KEEP: &[&str] = &[];

/// Names of the environment variables bound to the arguments of `C` whose
/// value, as reported by `var`, is empty and that are not in `keep`.
pub fn empty_env_vars<C: CommandFactory>(
    keep: &[&str],
    var: impl Fn(&str) -> Option<String>,
) -> Vec<String> {
    C::command()
        .get_arguments()
        .filter_map(|arg| arg.get_env().map(|e| e.to_string_lossy().into_owned()))
        .filter(|name| !keep.contains(&name.as_str()))
        .filter(|name| var(name).is_some_and(|v| v.is_empty()))
        .collect()
}

/// Removes the empty environment variables bound to the arguments of `C`,
/// except those in `keep`.
///
/// # Safety
/// No other thread may be running.
pub unsafe fn scrub_empty_env<C: CommandFactory>(keep: &[&str]) {
    for name in empty_env_vars::<C>(keep, |name| std::env::var(name).ok()) {
        std::env::remove_var(&name);
    }
}

/// Command-line arguments for EdgeFirst Replay Node.
///
/// This structure defines all configuration options for the replay node,
/// including MCAP file selection, playback control, Zenoh configuration,
/// and debugging options. Arguments can be specified via command line or
/// environment variables.
///
/// # Example
///
/// ```bash
/// # Via command line
/// edgefirst-replay recording.mcap --replay-speed 2.0
///
/// # Via environment variables
/// export MCAP=/path/to/recording.mcap
/// export REPLAY_SPEED=2.0
/// edgefirst-replay
/// ```
#[derive(Debug, Clone, Parser)]
#[command(author, version, about, long_about = None)]
pub struct Args {
    /// Path to the MCAP recording file to replay
    #[arg(env = "MCAP", required = true)]
    pub mcap: PathBuf,

    /// Replay speed multiplier (must be greater than 0)
    #[arg(short, long, env = "REPLAY_SPEED", default_value = "1.0", value_parser = parse_replay_speed)]
    pub replay_speed: f64,

    /// Zenoh topic for synthesized CameraFrame (decoder-native NV12 dma-buf)
    #[arg(long, default_value = "camera/frame", value_parser = parse_output_topic)]
    pub dma_topic: String,

    /// Zenoh topic for hal-decoded RGBA sensor_msgs/Image output (e.g.
    /// `camera/image`). Empty disables this side channel; the camera-native
    /// CameraFrame publish on `--dma-topic` is unaffected.
    #[arg(long, env = "CAMERA_IMAGE_TOPIC", default_value = "", value_parser = parse_output_topic)]
    pub camera_image_topic: String,

    /// Number of RGBA destination buffers pre-allocated for the hal image
    /// path. Ignored when --camera-image-topic is empty.
    #[arg(long, env = "CAMERA_IMAGE_BUFFERS", default_value = "4")]
    pub camera_image_buffers: usize,

    /// List all topics in the MCAP file and exit
    #[arg(short, long)]
    pub list: bool,

    /// Replay the MCAP file only once (no looping)
    #[arg(short, long)]
    pub one_shot: bool,

    /// Stop the system services that publish the replayed topics
    #[arg(short, long)]
    pub system: bool,

    /// Zenoh topics to publish (space-delimited; empty = publish all)
    #[arg(short, long, env = "TOPICS", value_delimiter = ' ', value_parser = parse_topics)]
    pub topics: Vec<Option<OwnedKeyExpr>>,

    /// Zenoh topics to ignore during replay (space-delimited)
    #[arg(short, long, env = "IGNORE_TOPICS", required = false, value_delimiter = ' ', value_parser = parse_topics)]
    pub ignore_topics: Vec<Option<OwnedKeyExpr>>,

    /// Topics that command the robot to publish as well (space-delimited).
    /// They are held back unless named here: cmd_vel, safety_stop, estop,
    /// controller/stop, controller/mode, controller/cmd, follow/enable,
    /// follow/cmd, planner/goal_pose, planner/goal, robot/cmd_vel,
    /// robot/safety_stop, robot/estop.
    ///
    /// The names are matched exactly. Commands recorded from a robot whose
    /// command topics have other names are published: check the topics of the
    /// recording with --list, and name those in --ignore-topics
    #[arg(long, env = "ALLOW_COMMAND_TOPICS", value_delimiter = ' ', value_parser = parse_command_topic)]
    pub allow_command_topics: Vec<Option<String>>,

    /// Hostname to remove from the start of the recorded topic names, for
    /// recordings that do not say which host made them. It is ignored for
    /// recordings that do
    #[arg(long, env = "RECORDED_HOSTNAME", value_parser = parse_hostname)]
    pub recorded_hostname: Option<String>,

    /// Shift message stamps and sample timestamps by one fixed amount per
    /// loop, so that the recording starts at the current time
    #[arg(long, env = "RESTAMP")]
    pub restamp: bool,

    /// Application log level
    #[arg(long, env = "RUST_LOG", default_value = "info")]
    pub rust_log: LevelFilter,

    /// Enable Tracy profiler broadcast
    #[arg(long, env = "TRACY")]
    pub tracy: bool,

    /// Zenoh participant mode (peer, client, or router)
    #[arg(long, env = "MODE", default_value = "peer")]
    mode: WhatAmI,

    /// Zenoh endpoints to connect to (can specify multiple)
    #[arg(long, env = "CONNECT")]
    connect: Vec<String>,

    /// Zenoh endpoints to listen on (can specify multiple)
    #[arg(long, env = "LISTEN")]
    listen: Vec<String>,

    /// Disable Zenoh multicast peer discovery
    #[arg(long, env = "NO_MULTICAST_SCOUTING")]
    no_multicast_scouting: bool,
}

fn parse_replay_speed(s: &str) -> Result<f64, String> {
    let speed: f64 = s
        .parse()
        .map_err(|_| format!("'{s}' is not a valid number"))?;
    if speed <= 0.0 {
        return Err("replay speed must be greater than 0".to_string());
    }
    if !speed.is_finite() {
        return Err("replay speed must be a finite number".to_string());
    }
    Ok(speed)
}

// Parse into Ok(None) when the topic string is empty. This covers the edge case
// of TOPICS="". Later this will be filtered out with `remove_none`
fn parse_topics(topics: &str) -> Result<Option<OwnedKeyExpr>, String> {
    if topics.is_empty() {
        return Ok(None);
    }
    match OwnedKeyExpr::autocanonize(relative(topics).to_owned()) {
        Ok(v) => Ok(Some(v)),
        Err(_) => Err(format!("Could not parse topic: {topics}")),
    }
}

/// Parses one of [`COMMAND_TOPICS`]. An empty string is `Ok(None)`.
fn parse_command_topic(topic: &str) -> Result<Option<String>, String> {
    if topic.is_empty() {
        return Ok(None);
    }
    let name = relative(topic);
    if COMMAND_TOPICS.contains(&name) {
        Ok(Some(name.to_owned()))
    } else {
        Err(format!("expected one of: {}", COMMAND_TOPICS.join(", ")))
    }
}

/// Parses a hostname, which is a single segment of a topic name.
fn parse_hostname(name: &str) -> Result<String, String> {
    let is_segment = !name.contains('/') && publish_key(name).is_some();
    is_segment
        .then(|| name.to_owned())
        .ok_or_else(|| format!("'{name}' is not a hostname"))
}

/// Parses the topic of a generated stream. An empty string is kept.
fn parse_output_topic(topic: &str) -> Result<String, String> {
    if topic.is_empty() {
        return Ok(String::new());
    }
    let key = publish_key(topic).ok_or_else(|| format!("'{topic}' is not a topic name"))?;
    if COMMAND_TOPICS.contains(&key.as_str()) {
        return Err(format!("'{key}' commands the robot"));
    }
    Ok(key.to_string())
}

/// System hostname used as the Zenoh session namespace.
fn zenoh_namespace() -> String {
    let raw = nix::unistd::gethostname()
        .map(|h| h.to_string_lossy().into_owned())
        .unwrap_or_default();
    zenoh_namespace_from(raw)
}

/// `raw`, or `localhost` when it is not a single key segment.
fn zenoh_namespace_from(raw: String) -> String {
    if raw.is_empty() || raw.contains('/') {
        warn!("system hostname `{raw}` is empty or contains '/', using \"localhost\"");
        "localhost".into()
    } else {
        raw
    }
}

impl From<Args> for Config {
    fn from(args: Args) -> Self {
        let mut config = Config::default();

        config
            .insert_json5("namespace", &json!(zenoh_namespace()).to_string())
            .unwrap();

        config
            .insert_json5("mode", &json!(args.mode).to_string())
            .unwrap();

        if !args.connect.is_empty() {
            config
                .insert_json5("connect/endpoints", &json!(args.connect).to_string())
                .unwrap();
        }

        if !args.listen.is_empty() {
            config
                .insert_json5("listen/endpoints", &json!(args.listen).to_string())
                .unwrap();
        }

        if args.no_multicast_scouting {
            config
                .insert_json5("scouting/multicast/enabled", &json!(false).to_string())
                .unwrap();
        }

        config
            .insert_json5("scouting/multicast/interface", &json!("lo").to_string())
            .unwrap();

        config
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(options: &[&str]) -> Result<Args, clap::Error> {
        Args::try_parse_from(["edgefirst-replay", "a.mcap"].iter().chain(options))
    }

    fn names(topics: &[Option<OwnedKeyExpr>]) -> Vec<&str> {
        topics.iter().flatten().map(|t| t.as_str()).collect()
    }

    #[test]
    fn defaults_hold_command_topics_and_keep_recorded_times() {
        let args = parse(&[]).unwrap();
        assert!(args.allow_command_topics.is_empty());
        assert!(!args.restamp);
        assert_eq!(args.dma_topic, "camera/frame");
        assert_eq!(args.camera_image_topic, "");
    }

    #[test]
    fn topics_are_accepted_with_and_without_the_leading_slash() {
        let args = parse(&["--topics", "/camera/** imu", "--ignore-topics", "/tf"]).unwrap();
        assert_eq!(names(&args.topics), ["camera/**", "imu"]);
        assert_eq!(names(&args.ignore_topics), ["tf"]);
        let args = parse(&["--dma-topic=/a/b", "--camera-image-topic=/c"]).unwrap();
        assert_eq!(args.dma_topic, "a/b");
        assert_eq!(args.camera_image_topic, "c");
    }

    #[test]
    fn empty_topic_lists_are_accepted() {
        let args = parse(&["--topics=", "--ignore-topics=", "--allow-command-topics="]).unwrap();
        assert!(names(&args.topics).is_empty());
        assert!(names(&args.ignore_topics).is_empty());
        assert_eq!(args.allow_command_topics.iter().flatten().count(), 0);
    }

    #[test]
    fn command_topics_are_released_by_name_only() {
        let args = parse(&["--allow-command-topics", "cmd_vel /planner/goal_pose"]).unwrap();
        let released: Vec<_> = args.allow_command_topics.iter().flatten().collect();
        assert_eq!(released, ["cmd_vel", "planner/goal_pose"]);
        for other in ["**", "planner/*", "odom", "all", "/unit-7/cmd_vel"] {
            assert!(
                parse(&["--allow-command-topics", other]).is_err(),
                "{other}"
            );
        }
    }

    #[test]
    fn generated_streams_cannot_use_a_command_topic_or_a_wildcard() {
        for option in ["--dma-topic", "--camera-image-topic"] {
            for topic in ["cmd_vel", "/planner/goal_pose", "camera/*", "a//b"] {
                assert!(parse(&[option, topic]).is_err(), "{option} {topic}");
            }
        }
    }

    #[test]
    fn the_session_is_namespaced_by_the_hostname() {
        let hostname = nix::unistd::gethostname().unwrap();
        let config = Config::from(parse(&[]).unwrap());
        assert_eq!(
            config.get_json("namespace").unwrap(),
            json!(hostname.to_string_lossy()).to_string()
        );
    }

    #[test]
    fn unusable_hostnames_fall_back() {
        assert_eq!(zenoh_namespace_from("unit-1".into()), "unit-1");
        assert_eq!(zenoh_namespace_from(String::new()), "localhost");
        assert_eq!(zenoh_namespace_from("a/b".into()), "localhost");
    }

    /// Variables with a default other than an empty value that take that
    /// default when they are empty.
    const DEFAULT_WHEN_EMPTY: [&str; 7] = [
        "REPLAY_SPEED",
        "CAMERA_IMAGE_BUFFERS",
        "RESTAMP",
        "RUST_LOG",
        "TRACY",
        "MODE",
        "NO_MULTICAST_SCOUTING",
    ];

    fn lookup<'a>(vars: &'a [(&'a str, &'a str)]) -> impl Fn(&str) -> Option<String> + 'a {
        move |name| {
            let (_, value) = vars.iter().find(|(key, _)| *key == name)?;
            Some((*value).to_owned())
        }
    }

    #[test]
    fn variables_with_a_default_are_kept_or_listed() {
        for arg in Args::command().get_arguments() {
            let Some(env) = arg.get_env() else { continue };
            let name = env.to_string_lossy();
            if arg.get_default_values().iter().any(|d| !d.is_empty()) {
                assert!(
                    KEEP.contains(&&*name) || DEFAULT_WHEN_EMPTY.contains(&&*name),
                    "{name}"
                );
            }
        }
    }

    #[test]
    fn only_empty_variables_of_the_arguments_are_selected() {
        let vars = [
            ("CONNECT", ""),
            ("LISTEN", ""),
            ("MODE", "peer"),
            ("NOT_AN_ARGUMENT", ""),
        ];
        let names = empty_env_vars::<Args>(KEEP, lookup(&vars));
        assert_eq!(names, ["CONNECT", "LISTEN"]);
        assert!(empty_env_vars::<Args>(KEEP, lookup(&[])).is_empty());
    }

    #[test]
    fn kept_variables_are_not_selected() {
        let vars = [("CONNECT", ""), ("LISTEN", "")];
        let names = empty_env_vars::<Args>(&["LISTEN"], lookup(&vars));
        assert_eq!(names, ["CONNECT"]);
    }

    /// The part of `text` between `start` and the next `end`.
    fn between<'a>(text: &'a str, start: &str, end: &str) -> &'a str {
        let (_, rest) = text.split_once(start).expect(start);
        rest.split_once(end).expect(end).0
    }

    /// The parts of `text` between backquotes.
    fn quoted(text: &str) -> Vec<&str> {
        text.split('`').skip(1).step_by(2).collect()
    }

    #[test]
    fn the_documents_name_exactly_the_command_topics() {
        let command = Args::command();
        let option = command
            .get_arguments()
            .find(|arg| arg.get_id() == "allow_command_topics")
            .unwrap();
        let help = option.get_help().unwrap().to_string();
        let help = between(&(help + "."), "unless named here: ", ".").to_owned();

        let readme = between(
            include_str!("../README.md"),
            "### Topics that command the robot\n",
            "\n### ",
        );
        let settings = between(
            include_str!("../replay.default"),
            "# Wildcards are not accepted.\n# Accepted values:\n",
            "# Example: ALLOW_COMMAND_TOPICS",
        );
        let changes = include_str!("../CHANGELOG.md")
            .lines()
            .find(|line| line.contains("not published unless `--allow-command-topics`"))
            .unwrap();
        let changes = between(changes, "**Breaking:** ", " are not published");

        let documents = [
            ("help", help.split(", ").map(str::trim).collect()),
            (
                "README.md",
                readme
                    .lines()
                    .filter_map(|line| line.strip_prefix("| `")?.split('`').next())
                    .collect(),
            ),
            (
                "replay.default",
                settings
                    .lines()
                    .filter_map(|line| line.strip_prefix("#   "))
                    .collect(),
            ),
            ("CHANGELOG.md", quoted(changes)),
        ];
        let mut expected = COMMAND_TOPICS.to_vec();
        expected.sort_unstable();
        for (document, mut names) in documents {
            names.sort_unstable();
            assert_eq!(names, expected, "{document}");
        }
    }

    #[test]
    fn the_recorded_hostname_is_one_segment() {
        assert_eq!(parse_hostname("unit-7"), Ok("unit-7".to_string()));
        for name in ["", "/", "/unit-7", "unit-7/", "a/b", "*", "**", "a#b"] {
            assert!(parse_hostname(name).is_err(), "{name}");
        }
    }
}
