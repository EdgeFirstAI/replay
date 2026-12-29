// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Topic names and the choice of which recorded topics are published.

use std::collections::{BTreeMap, BTreeSet};
use zenoh::key_expr::OwnedKeyExpr;

/// Topics that command the robot.
pub const COMMAND_TOPICS: [&str; 11] = [
    "cmd_vel",
    "safety_stop",
    "estop",
    "controller/stop",
    "controller/mode",
    "controller/cmd",
    "follow/enable",
    "planner/goal_pose",
    "planner/goal",
    "robot/cmd_vel",
    "robot/safety_stop",
];

/// Topic the recorder writes clock steps to.
pub const CLOCK_STEP_TOPIC: &str = "clock_step";

/// Returns `topic` without its leading `/`.
pub fn relative(topic: &str) -> &str {
    topic.strip_prefix('/').unwrap_or(topic)
}

/// Returns the Zenoh key `topic` is published on, or `None` when the name is
/// not a valid key or contains a wildcard.
pub fn publish_key(topic: &str) -> Option<OwnedKeyExpr> {
    OwnedKeyExpr::new(relative(topic))
        .ok()
        .filter(|key| !key.is_wild())
}

/// Recorded topics sorted by what replay does with them.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Selection {
    /// Topics to publish, with the key of each.
    pub publish: BTreeMap<String, OwnedKeyExpr>,
    /// Command topics that are not published because they were not released.
    pub held_back: BTreeSet<String>,
    /// Topics whose name cannot be published on.
    pub invalid: BTreeSet<String>,
}

/// Selects the topics to publish.
///
/// `include` and `ignore` are key expressions; an empty `include` selects
/// every topic and `ignore` wins over `include`. A topic in
/// [`COMMAND_TOPICS`] also has to be named in `released`.
pub fn select<I>(
    recorded: I,
    include: &[OwnedKeyExpr],
    ignore: &[OwnedKeyExpr],
    released: &[String],
) -> Selection
where
    I: IntoIterator<Item = String>,
{
    let mut selection = Selection::default();
    for topic in recorded {
        if relative(&topic) == CLOCK_STEP_TOPIC {
            continue;
        }
        let Some(key) = publish_key(&topic) else {
            selection.invalid.insert(topic);
            continue;
        };
        let included = include.is_empty() || include.iter().any(|t| t.includes(&key));
        if !included || ignore.iter().any(|t| t.includes(&key)) {
            continue;
        }
        if COMMAND_TOPICS.contains(&key.as_str()) && !released.iter().any(|t| t == key.as_str()) {
            selection.held_back.insert(topic);
            continue;
        }
        selection.publish.insert(topic, key);
    }
    selection
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(names: &[&str]) -> Vec<OwnedKeyExpr> {
        names
            .iter()
            .map(|n| OwnedKeyExpr::autocanonize(n.to_string()).unwrap())
            .collect()
    }

    fn recorded(names: &[&str]) -> Vec<String> {
        names.iter().map(|n| n.to_string()).collect()
    }

    fn published(selection: &Selection) -> Vec<&str> {
        selection.publish.values().map(|k| k.as_str()).collect()
    }

    fn recorded_commands() -> Vec<String> {
        COMMAND_TOPICS.iter().map(|t| format!("/{t}")).collect()
    }

    #[test]
    fn keys_drop_the_leading_slash() {
        let s = select(
            recorded(&["/camera/h264", "imu", "/costmap/obstacles/dynamic"]),
            &[],
            &[],
            &[],
        );
        assert_eq!(
            published(&s),
            ["camera/h264", "costmap/obstacles/dynamic", "imu"]
        );
    }

    #[test]
    fn command_topics_are_held_back_by_default() {
        let s = select(recorded_commands(), &[], &[], &[]);
        assert!(s.publish.is_empty(), "{s:?}");
        assert_eq!(s.held_back.len(), COMMAND_TOPICS.len());
    }

    #[test]
    fn the_controllers_inputs_and_commands_are_held_back() {
        let names = [
            "/controller/mode",
            "/controller/cmd",
            "/controller/stop",
            "/planner/goal",
            "/planner/goal_pose",
            "/robot/cmd_vel",
            "/robot/safety_stop",
        ];
        let s = select(recorded(&names), &[], &[], &[]);
        assert!(s.publish.is_empty(), "{s:?}");
    }

    #[test]
    fn including_a_command_topic_does_not_release_it() {
        for pattern in ["**", "cmd_vel", "planner/*"] {
            let s = select(recorded_commands(), &keys(&[pattern]), &[], &[]);
            assert!(s.publish.is_empty(), "{pattern}: {s:?}");
        }
    }

    #[test]
    fn only_the_released_command_topic_is_published() {
        for released in COMMAND_TOPICS {
            let s = select(recorded_commands(), &[], &[], &[released.to_string()]);
            assert_eq!(published(&s), [released]);
            assert_eq!(s.held_back.len(), COMMAND_TOPICS.len() - 1);
        }
    }

    #[test]
    fn a_released_command_topic_still_obeys_the_filters() {
        let released = ["cmd_vel".to_string()];
        let ignored = select(recorded(&["/cmd_vel"]), &[], &keys(&["cmd_vel"]), &released);
        assert!(ignored.publish.is_empty());
        let excluded = select(recorded(&["/cmd_vel"]), &keys(&["imu"]), &[], &released);
        assert!(excluded.publish.is_empty());
    }

    #[test]
    fn topics_beside_the_command_topics_are_published() {
        let names = ["/controller/status", "/planner/plan", "/follow/status"];
        let s = select(recorded(&names), &[], &[], &[]);
        assert_eq!(s.publish.len(), names.len());
    }

    #[test]
    fn filters_match_the_published_key() {
        let names = ["/camera/h264", "/camera/info", "/costmap/map", "/tf"];
        let s = select(
            recorded(&names),
            &keys(&["camera/**", "costmap/**"]),
            &keys(&["costmap/*"]),
            &[],
        );
        assert_eq!(published(&s), ["camera/h264", "camera/info"]);
    }

    #[test]
    fn clock_steps_are_never_published() {
        for include in [vec![], keys(&["clock_step"])] {
            let s = select(recorded(&["/clock_step", "/imu"]), &include, &[], &[]);
            assert!(!s.publish.contains_key("/clock_step"));
        }
    }

    #[test]
    fn names_that_are_not_single_keys_are_not_published() {
        let names = ["/**", "/*", "/cmd_$*", "//cmd_vel", "/a#b", "/"];
        let s = select(recorded(&names), &[], &[], &[]);
        assert!(s.publish.is_empty(), "{s:?}");
        assert_eq!(s.invalid.len(), names.len());
    }
}
