// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! System service management for topic conflict resolution.

use crate::topics::relative;
use log::{debug, info};
use std::{
    collections::{BTreeSet, HashMap},
    process::{Command, Output},
};

/// Exit status of `systemctl stop` for a unit that is not loaded.
const NOT_LOADED: i32 = 5;

/// Output of `systemctl is-active` for a unit that is not running.
const STOPPED_STATES: [&str; 3] = ["inactive", "failed", "unknown"];

/// Prefix of the unit names on images that install the services under their
/// package name.
const UNIT_PREFIX: &str = "edgefirst-";

/// Maps topics to the services that publish them.
pub struct ServiceHandler {
    services: HashMap<String, Vec<String>>,
    /// The `systemctl` program and the arguments before its action.
    systemctl: Vec<String>,
}

impl ServiceHandler {
    pub fn new() -> Self {
        let services =
            serde_json::from_str(include_str!("services.json")).expect("services.json is valid");
        Self {
            services,
            systemctl: vec!["systemctl".to_owned()],
        }
    }

    /// Whether a listed topic starts with `segment`.
    pub fn is_known(&self, segment: &str) -> bool {
        self.topics()
            .any(|topic| topic.split('/').next() == Some(segment))
    }

    /// The listed topics.
    pub fn topics(&self) -> impl Iterator<Item = &str> {
        self.services.keys().map(String::as_str)
    }

    /// Stops the services that publish any of `topics`, under both of their
    /// unit names. Units that are not installed or not running are skipped.
    /// Returns an error that names the first unit that could not be stopped.
    pub fn stop_services<I>(&self, topics: I) -> Result<(), String>
    where
        I: IntoIterator<Item: AsRef<str>>,
    {
        self.units(topics)
            .iter()
            .try_for_each(|unit| self.stop_unit(unit))
    }

    fn units<I>(&self, topics: I) -> BTreeSet<String>
    where
        I: IntoIterator<Item: AsRef<str>>,
    {
        topics
            .into_iter()
            .flat_map(|topic| self.topic_services(topic.as_ref()).to_vec())
            .flat_map(|service| [service.clone(), format!("{UNIT_PREFIX}{service}")])
            .collect()
    }

    /// Services listed for the topic itself, or else for its first segment.
    fn topic_services(&self, topic: &str) -> &[String] {
        let topic = relative(topic);
        let first = topic.split('/').next().unwrap_or_default();
        self.services
            .get(topic)
            .or_else(|| self.services.get(first))
            .map_or(&[], Vec::as_slice)
    }

    /// Stops `unit` and returns why it may still be running.
    fn stop_unit(&self, unit: &str) -> Result<(), String> {
        debug!("Stopping {unit}");
        let stop = self.systemctl("stop", unit)?;
        if stop.status.success() {
            info!("Stopped {unit}");
            return Ok(());
        }
        if stop.status.code() == Some(NOT_LOADED) {
            debug!("{unit} is not installed");
            return Ok(());
        }
        let state = self.systemctl("is-active", unit)?;
        let state = String::from_utf8_lossy(&state.stdout);
        if STOPPED_STATES.contains(&state.trim()) {
            debug!("{unit} is not running");
            return Ok(());
        }
        let reason = String::from_utf8_lossy(&stop.stderr);
        Err(format!("Could not stop {unit}: {}", reason.trim()))
    }

    fn systemctl(&self, action: &str, unit: &str) -> Result<Output, String> {
        let (program, options) = self.systemctl.split_first().expect("a program");
        Command::new(program)
            .args(options)
            .args([action, unit])
            .output()
            .map_err(|e| format!("Could not stop {unit}: {program}: {e}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::topics::COMMAND_TOPICS;

    fn units(topics: &[&str]) -> Vec<String> {
        let topics: Vec<String> = topics.iter().map(|t| t.to_string()).collect();
        ServiceHandler::new().units(&topics).into_iter().collect()
    }

    #[test]
    fn both_unit_names_are_stopped() {
        assert_eq!(units(&["/camera/h264"]), ["camera", "edgefirst-camera"]);
        assert_eq!(units(&["gps"]), ["edgefirst-navsat", "navsat"]);
    }

    #[test]
    fn navigation_topics_stop_their_services() {
        for (topic, service) in [
            ("/costmap/obstacles/dynamic", "costmap"),
            ("/planner/plan", "planner"),
            ("/controller/status", "controller"),
            ("/cmd_vel", "controller"),
            ("/safety_stop", "controller"),
            ("/odometry", "odometry"),
        ] {
            let expected = BTreeSet::from([service.to_string(), format!("edgefirst-{service}")]);
            assert_eq!(BTreeSet::from_iter(units(&[topic])), expected, "{topic}");
        }
    }

    #[test]
    fn a_topic_with_two_publishers_stops_both() {
        assert_eq!(
            units(&["/tf"]),
            [
                "costmap",
                "edgefirst-costmap",
                "edgefirst-odometry",
                "odometry"
            ]
        );
    }

    #[test]
    fn topics_a_service_only_reads_do_not_stop_it() {
        assert!(units(&[
            "/planner/goal_pose",
            "/controller/stop",
            "/controller/mode",
            "/tf_static",
            "/unknown"
        ])
        .is_empty());
    }

    #[test]
    fn a_service_whose_topics_are_ignored_is_not_stopped() {
        let recorded = ["/camera/h264", "/model/output", "/model/info"];
        let ignored = ["model/**".try_into().unwrap()];
        let recorded = std::collections::HashSet::from(recorded.map(String::from));
        let selection = crate::topics::select(recorded, &[], &ignored, &[], None);
        let published: Vec<_> = selection.publish.values().map(|k| k.as_str()).collect();
        assert_eq!(units(&published), ["camera", "edgefirst-camera"]);
    }

    #[test]
    fn a_service_is_stopped_once() {
        assert_eq!(units(&["/camera/h264", "/camera/info"]).len(), 2);
    }

    /// Stops the services of `/camera/info` and `/imu` with a shell script in
    /// place of `systemctl`, whose `$1` is the action and `$2` the unit.
    fn stop_with(script: &str) -> Result<(), String> {
        let handler = ServiceHandler {
            systemctl: ["sh", "-c", script, "systemctl"].map(String::from).into(),
            ..ServiceHandler::new()
        };
        handler.stop_services(&["/camera/info".to_string(), "/imu".to_string()])
    }

    #[test]
    fn units_that_stop_or_are_not_installed_are_no_error() {
        assert_eq!(stop_with("exit 0"), Ok(()));
        assert_eq!(stop_with("[ $1 = stop ] && exit 5; echo active"), Ok(()));
        assert_eq!(
            stop_with("case $2 in edgefirst-*) exit 5;; esac; [ $1 = stop ]"),
            Ok(())
        );
    }

    #[test]
    fn units_that_are_not_running_are_no_error() {
        for state in STOPPED_STATES {
            let script = format!("[ $1 = stop ] && exit 1; echo {state}; exit 3");
            assert_eq!(stop_with(&script), Ok(()), "{state}");
        }
    }

    #[test]
    fn a_unit_that_keeps_running_is_an_error_that_names_it() {
        for state in ["active", "activating", "deactivating", "reloading", ""] {
            let script = format!(
                "[ $2 = imu ] || exit 0; [ $1 = stop ] && {{ echo denied >&2; exit 4; }}; \
                 echo {state}"
            );
            assert_eq!(
                stop_with(&script),
                Err("Could not stop imu: denied".to_string()),
                "{state}"
            );
        }
    }

    #[test]
    fn no_unit_is_stopped_after_an_error() {
        let error = stop_with("[ $1 = stop ] && { echo $2 >&2; exit 1; }; echo active");
        assert_eq!(error, Err("Could not stop camera: camera".to_string()));
    }

    #[test]
    fn a_missing_systemctl_is_an_error() {
        let handler = ServiceHandler {
            systemctl: vec!["/nonexistent/systemctl".to_string()],
            ..ServiceHandler::new()
        };
        let error = handler.stop_services(&["/imu".to_string()]).unwrap_err();
        assert!(error.contains("edgefirst-imu"), "{error}");
        assert_eq!(handler.stop_services(&["/unknown".to_string()]), Ok(()));
    }

    /// Topics that no stopped service publishes and that do not command the
    /// robot.
    const HARMLESS: [&str; 1] = ["tf_static"];

    #[test]
    fn topics_without_a_service_are_held_back_or_harmless() {
        for (topic, services) in &ServiceHandler::new().services {
            assert!(
                !services.is_empty()
                    || COMMAND_TOPICS.contains(&topic.as_str())
                    || HARMLESS.contains(&topic.as_str()),
                "{topic}"
            );
        }
        assert!(HARMLESS.iter().all(|t| !COMMAND_TOPICS.contains(t)));
    }

    #[test]
    fn every_command_topic_is_listed() {
        let handler = ServiceHandler::new();
        for topic in COMMAND_TOPICS {
            assert!(handler.services.contains_key(topic), "{topic}");
        }
    }
}
