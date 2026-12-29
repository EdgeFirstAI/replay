// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! System service management for topic conflict resolution.

use crate::topics::relative;
use log::{debug, info, warn};
use std::{
    collections::{BTreeSet, HashMap},
    process::Command,
};

/// Exit status of `systemctl stop` for a unit that is not loaded.
const NOT_LOADED: i32 = 5;

/// Prefix of the unit names on images that install the services under their
/// package name.
const UNIT_PREFIX: &str = "edgefirst-";

/// Maps topics to the services that publish them.
pub struct ServiceHandler {
    services: HashMap<String, Vec<String>>,
}

impl ServiceHandler {
    pub fn new() -> Self {
        let services =
            serde_json::from_str(include_str!("services.json")).expect("services.json is valid");
        Self { services }
    }

    /// Stops the services that publish any of `topics`, under both of their
    /// unit names. Units that are not installed are skipped.
    pub fn stop_services<'a, I>(&self, topics: I)
    where
        I: IntoIterator<Item = &'a String>,
    {
        for unit in self.units(topics) {
            Self::stop_unit(&unit);
        }
    }

    fn units<'a, I>(&self, topics: I) -> BTreeSet<String>
    where
        I: IntoIterator<Item = &'a String>,
    {
        topics
            .into_iter()
            .flat_map(|topic| self.topic_services(topic))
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

    fn stop_unit(unit: &str) {
        debug!("Stopping {unit}");
        match Command::new("systemctl").args(["stop", unit]).output() {
            Err(e) => warn!("Could not stop {unit}: {e}"),
            Ok(out) if out.status.success() => info!("Stopped {unit}"),
            Ok(out) if out.status.code() == Some(NOT_LOADED) => {
                debug!("{unit} is not installed")
            }
            Ok(out) => warn!("Could not stop {unit}: {out:?}"),
        }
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
    fn a_service_is_stopped_once() {
        assert_eq!(units(&["/camera/h264", "/camera/info"]).len(), 2);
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
