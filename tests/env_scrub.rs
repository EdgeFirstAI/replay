// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Checks in a real process that empty environment variables count as unset.
//!
//! Built with `harness = false`, so `main` is the only thread. `main` handles
//! the options `cargo test` and `cargo nextest` use to list and select tests.
#![allow(dead_code, unused_imports)]

#[path = "../src/args.rs"]
mod args;
#[path = "../src/topics.rs"]
mod topics;

use args::{scrub_empty_env, Args, KEEP};
use clap::{CommandFactory, Parser};
use tracing::level_filters::LevelFilter;
use zenoh::Config;

const ARGV: [&str; 2] = ["edgefirst-replay", "a.mcap"];

/// The single test this binary provides, as reported to the harness.
const TEST_NAME: &str = "empty_env_is_treated_as_unset";

/// libtest flags other than `--skip` that consume the following argument.
const VALUE_FLAGS: [&str; 5] = [
    "--test-threads",
    "--format",
    "--logfile",
    "--color",
    "--shuffle-seed",
];

/// What the harness asked this binary to do.
struct Request {
    list: bool,
    ignored: bool,
    exact: bool,
    filters: Vec<String>,
    /// Patterns from `--skip <pat>` / `--skip=<pat>`; a match deselects the test.
    skips: Vec<String>,
}

fn parse_request(argv: impl IntoIterator<Item = String>) -> Request {
    let mut req = Request {
        list: false,
        ignored: false,
        exact: false,
        filters: Vec::new(),
        skips: Vec::new(),
    };
    let mut argv = argv.into_iter();
    while let Some(arg) = argv.next() {
        match arg.as_str() {
            "--list" => req.list = true,
            "--ignored" => req.ignored = true,
            "--exact" => req.exact = true,
            "--skip" => req.skips.extend(argv.next()),
            flag if flag.starts_with("--skip=") => {
                req.skips.push(flag["--skip=".len()..].to_owned());
            }
            flag if VALUE_FLAGS.contains(&flag) => {
                argv.next();
            }
            flag if flag.starts_with('-') => {}
            filter => req.filters.push(filter.to_owned()),
        }
    }
    req
}

/// libtest matching: substring by default, equality under `--exact`.
fn matches(req: &Request, pattern: &str) -> bool {
    if req.exact {
        pattern == TEST_NAME
    } else {
        TEST_NAME.contains(pattern)
    }
}

/// Selected when it passes the positional filter (if any) and no `--skip`
/// pattern matches, mirroring libtest.
fn selected(req: &Request) -> bool {
    let filtered_in = req.filters.is_empty() || req.filters.iter().any(|f| matches(req, f));
    filtered_in && !req.skips.iter().any(|s| matches(req, s))
}

/// Names and values set in `replay.default`.
fn shipped_settings() -> Vec<(&'static str, &'static str)> {
    include_str!("../replay.default")
        .lines()
        .filter(|line| !line.starts_with('#'))
        .filter_map(|line| line.split_once('='))
        .map(|(name, value)| (name, value.trim_matches('"')))
        .collect()
}

/// Sets `vars`, removes the empty ones and parses the arguments.
fn parse_with(vars: &[(&str, &str)]) -> Args {
    for (name, value) in vars {
        std::env::set_var(name, value);
    }
    // SAFETY: `main` is the only thread.
    unsafe { scrub_empty_env::<Args>(KEEP) };
    for (name, value) in vars {
        let expected = (!value.is_empty()).then_some(*value);
        assert_eq!(std::env::var(name).ok().as_deref(), expected, "{name}");
    }
    Args::try_parse_from(ARGV).expect("the arguments must parse")
}

/// Checks that `args` and the session configuration have their defaults.
fn assert_defaults(args: Args) {
    assert_eq!(args.replay_speed, 1.0);
    assert_eq!(args.camera_image_topic, "");
    assert_eq!(args.camera_image_buffers, 4);
    assert_eq!(args.topics.iter().flatten().count(), 0);
    assert_eq!(args.ignore_topics.iter().flatten().count(), 0);
    assert_eq!(args.allow_command_topics.iter().flatten().count(), 0);
    assert!(!args.restamp);
    assert!(!args.tracy);
    assert_eq!(args.rust_log, LevelFilter::INFO);

    let config = Config::from(args);
    let unset = Config::default();
    assert_eq!(config.get_json("mode").unwrap(), "\"peer\"");
    for key in ["connect/endpoints", "listen/endpoints"] {
        assert_eq!(config.get_json(key).ok(), unset.get_json(key).ok(), "{key}");
    }
}

fn main() {
    let req = parse_request(std::env::args().skip(1));
    // This binary has no #[ignore]d tests, so `--ignored` selects nothing.
    if req.list {
        if !req.ignored && selected(&req) {
            println!("{TEST_NAME}: test");
        }
        return;
    }
    if req.ignored || !selected(&req) {
        return;
    }

    let bound: Vec<String> = Args::command()
        .get_arguments()
        .filter_map(|arg| arg.get_env().map(|e| e.to_string_lossy().into_owned()))
        .collect();
    for (name, _) in shipped_settings() {
        assert!(bound.iter().any(|b| b == name), "{name} has no argument");
    }

    for name in &bound {
        std::env::set_var(name, "");
    }
    assert!(Args::try_parse_from(ARGV).is_err());

    let empty: Vec<_> = bound.iter().map(|name| (name.as_str(), "")).collect();
    assert_defaults(parse_with(&empty));
    assert_defaults(parse_with(&shipped_settings()));
    println!("env_scrub: ok");
}
