// Copyright 2026 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Topic names and the choice of which recorded topics are published.

use std::collections::{BTreeMap, BTreeSet};
use zenoh::key_expr::OwnedKeyExpr;

/// Topics that command the robot, by their exact names.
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

/// Returns `topic` without its leading `/` and without `host` when that is
/// its first segment, and whether `host` was removed.
pub fn without_host<'a>(topic: &'a str, host: Option<&str>) -> (&'a str, bool) {
    let name = relative(topic);
    let bare = host.and_then(|host| name.strip_prefix(host)?.strip_prefix('/'));
    (bare.unwrap_or(name), bare.is_some())
}

/// Returns the Zenoh key `topic` is published on, or `None` when the name is
/// not a valid key or contains a wildcard.
pub fn publish_key(topic: &str) -> Option<OwnedKeyExpr> {
    single_key(relative(topic))
}

fn single_key(name: &str) -> Option<OwnedKeyExpr> {
    OwnedKeyExpr::new(name).ok().filter(|key| !key.is_wild())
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
/// [`COMMAND_TOPICS`] also has to be named in `released`. All of them apply to
/// the names without `host`, the hostname that recorded topics start with.
pub fn select<I>(
    recorded: I,
    include: &[OwnedKeyExpr],
    ignore: &[OwnedKeyExpr],
    released: &[String],
    host: Option<&str>,
) -> Selection
where
    I: IntoIterator<Item = String>,
{
    let mut selection = Selection::default();
    for topic in recorded {
        let (name, _) = without_host(&topic, host);
        if name == CLOCK_STEP_TOPIC {
            continue;
        }
        let Some(key) = single_key(name) else {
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
            None,
        );
        assert_eq!(
            published(&s),
            ["camera/h264", "costmap/obstacles/dynamic", "imu"]
        );
    }

    #[test]
    fn command_topics_are_held_back_by_default() {
        let s = select(recorded_commands(), &[], &[], &[], None);
        assert!(s.publish.is_empty(), "{s:?}");
        assert_eq!(s.held_back.len(), COMMAND_TOPICS.len());
    }

    #[test]
    fn including_a_command_topic_does_not_release_it() {
        for pattern in ["**", "cmd_vel", "planner/*"] {
            let s = select(recorded_commands(), &keys(&[pattern]), &[], &[], None);
            assert!(s.publish.is_empty(), "{pattern}: {s:?}");
        }
    }

    #[test]
    fn only_the_released_command_topic_is_published() {
        for released in COMMAND_TOPICS {
            let s = select(recorded_commands(), &[], &[], &[released.to_string()], None);
            assert_eq!(published(&s), [released]);
            assert_eq!(s.held_back.len(), COMMAND_TOPICS.len() - 1);
        }
    }

    #[test]
    fn a_released_command_topic_still_obeys_the_filters() {
        let released = ["cmd_vel".to_string()];
        let ignored = select(
            recorded(&["/cmd_vel"]),
            &[],
            &keys(&["cmd_vel"]),
            &released,
            None,
        );
        assert!(ignored.publish.is_empty());
        let excluded = select(
            recorded(&["/cmd_vel"]),
            &keys(&["imu"]),
            &[],
            &released,
            None,
        );
        assert!(excluded.publish.is_empty());
    }

    #[test]
    fn only_exact_names_are_held_back() {
        let s = select(
            recorded(&["/base/cmd_vel", "/cmd_vel"]),
            &[],
            &[],
            &[],
            None,
        );
        assert_eq!(published(&s), ["base/cmd_vel"]);
    }

    #[test]
    fn topics_beside_the_command_topics_are_published() {
        let names = ["/controller/status", "/planner/plan", "/follow/status"];
        let s = select(recorded(&names), &[], &[], &[], None);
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
            None,
        );
        assert_eq!(published(&s), ["camera/h264", "camera/info"]);
    }

    #[test]
    fn clock_steps_are_never_published() {
        for include in [vec![], keys(&["clock_step"])] {
            let s = select(recorded(&["/clock_step", "/imu"]), &include, &[], &[], None);
            assert!(!s.publish.contains_key("/clock_step"));
        }
    }

    #[test]
    fn names_that_are_not_single_keys_are_not_published() {
        let names = ["/**", "/*", "/cmd_$*", "//cmd_vel", "/a#b", "/"];
        let s = select(recorded(&names), &[], &[], &[], None);
        assert!(s.publish.is_empty(), "{s:?}");
        assert_eq!(s.invalid.len(), names.len());
    }

    #[test]
    fn command_topics_behind_a_hostname_are_held_back() {
        for topic in COMMAND_TOPICS {
            let behind = format!("/unit-7/{topic}");
            for include in [vec![], keys(&["**"]), keys(&[topic])] {
                let recorded = recorded(&[&behind]);
                let s = select(recorded, &include, &[], &[], Some("unit-7"));
                assert!(s.publish.is_empty(), "{s:?}");
                assert_eq!(s.held_back, BTreeSet::from([behind.clone()]));
            }
            let released = [topic.to_string()];
            let s = select(recorded(&[&behind]), &[], &[], &released, Some("unit-7"));
            assert_eq!(published(&s), [topic]);
        }
    }

    #[test]
    fn the_hostname_is_removed_before_the_filters() {
        let names = ["/unit-7/camera/h264", "/unit-7/camera/info", "/unit-7/imu"];
        let s = select(
            recorded(&names),
            &keys(&["camera/**"]),
            &keys(&["camera/info"]),
            &[],
            Some("unit-7"),
        );
        assert_eq!(published(&s), ["camera/h264"]);
        assert!(s.publish.contains_key("/unit-7/camera/h264"));
    }

    #[test]
    fn only_a_whole_first_segment_is_removed_once() {
        for (topic, name) in [
            ("/unit-7/imu", "imu"),
            ("unit-7/imu", "imu"),
            ("/unit-7/unit-7/imu", "unit-7/imu"),
            ("/unit-70/imu", "unit-70/imu"),
            ("/base/unit-7/imu", "base/unit-7/imu"),
            ("/unit-7", "unit-7"),
        ] {
            assert_eq!(without_host(topic, Some("unit-7")).0, name);
        }
        let names = ["/unit-7//cmd_vel", "/unit-7/", "/unit-7/clock_step"];
        let s = select(recorded(&names), &[], &[], &[], Some("unit-7"));
        assert!(s.publish.is_empty(), "{s:?}");
    }
}
